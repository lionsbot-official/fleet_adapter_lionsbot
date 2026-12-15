# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Unit tests for a move that RMF sends while the robot is on its dock."""

from dataclasses import dataclass
import json
from pathlib import Path
import threading
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from ..enums.enums import CommandKind
from ..enums.enums import CommandResult
from ..LionsbotRobot import LionsbotRobot
from ..RobotClientAPI import RobotAPI
from ..utils.Coordinate import LionsbotCoord
from ..utils.MapTransform import MapTransform

FIXTURE = json.loads(
    (Path(__file__).parent / 'fixtures' / 'undock_before_move.json')
    .read_text())
ROBOT = FIXTURE['robot_id']
LEVEL = FIXTURE['level']
MAX_RETRIES = 5
# Polls of one undock attempt before its operation deadline passes.
POLLS_PER_ATTEMPT = 3


def coord(item):
    return LionsbotCoord(item['x'], item['y'], item['heading'])


class FakeCloud:
    '''The robot status WebSocket as the cloud serves it.

    The cloud parses a command's content into typed fields. It does not send
    a command whose `status` is not a JSON boolean to the robot, and replies
    to the client that the robot did not execute it. An accepted undock makes
    the robot leave its dock.
    '''

    def __init__(self):
        self.api = None
        self.frames = []
        self.rejected = []

    def send(self, message):
        frame = json.loads(message)
        frame.pop('time_stamp', None)
        status = frame.get('content', {}).get('status')
        if not isinstance(status, bool):
            self.rejected.append(frame)
            self.push({
                **FIXTURE['not_executed_reply'],
                'operation_fb': frame['operation_cmd'],
            })
            return
        self.frames.append(frame)
        if frame['operation_cmd'] == FIXTURE['undock_frame']['operation_cmd']:
            self.push(FIXTURE['statuses']['resting'])
            self.push(FIXTURE['undock_end_status'])

    def push(self, frame):
        self.api._on_robot_status_message(self, json.dumps(frame))


class OperationDeadline:
    '''An operation deadline that passes after a fixed number of polls.'''

    def __init__(self):
        self.polls = 0

    def start(self, execution):
        self.polls = 0
        return True

    def timed_out(self, execution):
        self.polls += 1
        return self.polls >= POLLS_PER_ATTEMPT


def make_api(cloud):
    '''Build a RobotAPI instance without starting its network threads.'''
    api = object.__new__(RobotAPI)
    api._lock = threading.Lock()
    api.token = 'test'
    api.token_expiry = float('inf')
    api.robot_names_by_uuid = {}
    api.robot_status = {}
    api.robot_operation_end_status = {}
    api._operation_success_fallback_seen_at = {}
    api.operation_end_status_grace_seconds = 60
    api._last_status_ws_message_at = None
    api.robot_status_ws_connection = cloud
    cloud.api = api
    return api


def transform():
    pytest.importorskip('nudged')
    return MapTransform.compute(
        tx_meters=0.0,
        ty_meters=0.0,
        rotation_in_radians=0.0,
        lbmap_translation_scale_factor=0.05,
        level_tx_pixels=0.0,
        level_ty_pixels=0.0,
        floorplan_scale_meters_per_pixel=0.05)


def make_robot(api):
    robot = LionsbotRobot.__new__(LionsbotRobot)
    robot.name = ROBOT
    robot.map_name = LEVEL
    robot.robot_map_names = {LEVEL: LEVEL}
    robot.robot_map_levels = {LEVEL: FIXTURE['robot_map_level']}
    robot.transforms = {LEVEL: transform()}
    robot.navigation_max_retries = MAX_RETRIES
    robot.max_timeout_sec = 300.0
    robot.graph = SimpleNamespace(all_known_lifts=[])
    robot._lift_in_use = None
    robot.node = MagicMock()
    deadline = OperationDeadline()
    robot.command_handle = MagicMock()
    robot.command_handle.start_operation_attempt.side_effect = deadline.start
    robot.command_handle.operation_timed_out.side_effect = deadline.timed_out
    robot._execution_is_active = MagicMock(return_value=True)
    robot._sleep = MagicMock(return_value=True)
    robot._finish_execution = MagicMock()
    robot._fail_execution = MagicMock()
    robot._dock_request = MagicMock(return_value=None)
    robot.api = api
    api.position = MagicMock(return_value=coord(FIXTURE['robot_on_dock']))
    api.send_navigation_command = MagicMock(return_value=True)
    api.navigate_robot = MagicMock(return_value=CommandResult.SUCCESS)
    return robot


def home_destination():
    goal = transform().robot_to_rmf_meters(coord(FIXTURE['home_goal']))
    return SimpleNamespace(
        map=LEVEL,
        position=[goal.x, goal.y, goal.orientation_radians],
        graph_index=0,
        name='home',
        dock=None,
        inside_lift=None,
    )


@dataclass(frozen=True)
class MoveWhileDockedCase:
    name: str
    status: str
    undock_frames: int
    moves: int


MOVE_CASES = [
    MoveWhileDockedCase(
        'RMF sends the docked and charging robot home',
        'docked_and_charging', undock_frames=1, moves=1),
    MoveWhileDockedCase(
        'RMF sends the resting robot home',
        'resting', undock_frames=0, moves=1),
]


@pytest.mark.parametrize(
    'case', MOVE_CASES, ids=[case.name for case in MOVE_CASES])
def test_move_while_docked_undocks_then_moves(case):
    cloud = FakeCloud()
    api = make_api(cloud)
    cloud.push(FIXTURE['statuses'][case.status])
    robot = make_robot(api)
    execution = MagicMock()

    robot._run_command_event(SimpleNamespace(
        kind=CommandKind.P2P,
        destination=home_destination(),
        execution=execution,
        description=None))

    assert cloud.rejected == []
    assert cloud.frames == \
        [FIXTURE['undock_frame']] * case.undock_frames
    assert api.send_navigation_command.call_count == case.moves
    robot._fail_execution.assert_not_called()
    robot._finish_execution.assert_called_once_with(execution)


@dataclass(frozen=True)
class CommandCase:
    name: str
    operation_cmd: str


COMMAND_CASES = [
    CommandCase(f'{operation_cmd} has a JSON boolean status', operation_cmd)
    for operation_cmd in FIXTURE['robot_status_commands']
]


def send_command(api, operation_cmd):
    if operation_cmd == FIXTURE['undock_frame']['operation_cmd']:
        return api.send_undocking_command(ROBOT)
    return api._send_robot_status_command(ROBOT, operation_cmd)


@pytest.mark.parametrize(
    'case', COMMAND_CASES, ids=[case.name for case in COMMAND_CASES])
def test_robot_status_command_content_is_typed(case):
    cloud = FakeCloud()
    api = make_api(cloud)

    assert send_command(api, case.operation_cmd)

    assert cloud.rejected == []
    assert [frame['operation_cmd'] for frame in cloud.frames] == \
        [case.operation_cmd]
