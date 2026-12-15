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

"""The pose that the adapter reports to RMF before, during and after a dock.

The replay feeds a recorded dock through the robot pose and robot status
WebSocket handlers, runs the dock command in its own thread as the adapter
does, and reads each state that the update loop sends to RMF.
"""

import json
import math
import threading
from collections import namedtuple
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock
from unittest.mock import patch

import pytest
import yaml

from .. import LionsbotRobot as robot_module
from .. import RobotClientAPI as client_module
from ..enums.enums import OperationEndStatus
from ..enums.enums import RobotFeedback
from ..enums.enums import RobotRuntimeStatusText
from ..LiftMoveTracker import MESSAGE_OPERATION_KEY
from ..LionsbotRobot import LionsbotRobot
from ..models.DockProcessContent import DockProcessContent
from ..RobotClientAPI import RobotAPI
from ..utils.Coordinate import LionsbotCoord
from .test_dock_request import transform

REPLAY = yaml.safe_load(
    (Path(__file__).parent / 'fixtures' / 'dock_replay.yaml').read_text())
LEVEL = REPLAY['level']
OTHER_LEVEL = 'L1'
ROBOT = 'R3VAC-B00000'
DOCK = 'L13_charger'
DOCK_END_TIME = next(
    event['t'] for event in REPLAY['events'] if 'dock_end' in event)
LAST_TIME = REPLAY['events'][-1]['t']
FIRST_DOCK = REPLAY['docked_poses']['first_dock']
SECOND_DOCK = REPLAY['docked_poses']['second_dock']
FAR_FROM_CHARGERS = [100.0, 100.0, 0.0]
OTHER_CHARGER_PIXELS = [300.0, 200.0, 0.0]
DOCKED_AT_OTHER_CHARGER = [290.0, 200.0, 0.0]
APPROACH_POINT = [511.0, 356.0, 0.0]
DOCKED = RobotRuntimeStatusText.DOCKED.value
CHARGING = RobotRuntimeStatusText.CHARGING.value
DOCKING = RobotRuntimeStatusText.DOCKING_IN_PROGRESS.value
DOCKING_MOVE = RobotRuntimeStatusText.DOCKING_MOVE.value
DOCKING_PAUSED = RobotRuntimeStatusText.DOCKING_PAUSED.value
UNDOCKING = RobotRuntimeStatusText.UNDOCKING.value
RESTING = RobotRuntimeStatusText.RESTING.value
WORKER_JOIN_SECONDS = 5.0
WORKER_POLL_SECONDS = 0.002
POSITION_TOLERANCE = 1e-9

ReportedState = namedtuple('ReportedState', 'map position battery')


def rmf_point(pixels):
    point = transform().robot_to_rmf_meters(
        LionsbotCoord(pixels[0], pixels[1], math.radians(pixels[2])))
    return point


CHARGER = rmf_point(REPLAY['charger_waypoint'] + [0.0])
OTHER_CHARGER = rmf_point(OTHER_CHARGER_PIXELS)


def make_api():
    with patch.object(RobotAPI, 'check_connection', return_value=False), \
            patch.object(client_module.threading, 'Thread'):
        api = RobotAPI('example.invalid', 'user', 'password')
    api.token = 'token'
    api.token_expiry = math.inf
    api.robot_status_ws_connection = MagicMock()
    with patch.object(client_module.websocket, 'WebSocketApp') as app:
        api.connect_to_robot_position_ws()
    api.feed_pose = app.call_args.kwargs['on_message']
    return api


def send_pose(api, pose):
    api.feed_pose(api.robot_pose_ws_connection, json.dumps({
        MESSAGE_OPERATION_KEY: RobotFeedback.ROBOT_POSE,
        'robot_id': ROBOT,
        'content': {'x': pose[0], 'y': pose[1], 'heading': pose[2]},
    }))


def send_status(api, status):
    api._on_robot_status_message(None, json.dumps({
        MESSAGE_OPERATION_KEY: RobotFeedback.TOUCHSCREEN_ROBOT_STATUS,
        'robot_id': ROBOT,
        'content': {'status': status, 'charging': status == CHARGING},
    }))


def send_dock_end(api):
    api._on_robot_status_message(None, json.dumps({
        MESSAGE_OPERATION_KEY: OperationEndStatus.DOCK_END_STATUS,
        'robot_id': ROBOT,
        'content': {'status': True},
    }))


def make_command_handle(execution):
    finished = threading.Event()
    command_handle = MagicMock()
    command_handle.active_execution.return_value = execution
    command_handle.is_active.side_effect = lambda _: not finished.is_set()
    command_handle.finish.side_effect = lambda _: finished.set()
    command_handle.operation_timed_out.return_value = False
    command_handle.wait.side_effect = (
        lambda seconds, _=None: not finished.wait(WORKER_POLL_SECONDS))
    return command_handle


def waypoint(index, point, level, charger):
    return SimpleNamespace(
        index=index, location=[point.x, point.y], map_name=level,
        charger=charger)


def make_graph(charger_level):
    waypoints = [
        waypoint(0, rmf_point(APPROACH_POINT), LEVEL, False),
        waypoint(1, OTHER_CHARGER, LEVEL, True),
        waypoint(2, CHARGER, charger_level, True),
    ]
    return SimpleNamespace(
        num_waypoints=len(waypoints), get_waypoint=waypoints.__getitem__)


def make_robot(api, charger_level=LEVEL):
    robot = LionsbotRobot.__new__(LionsbotRobot)
    robot.name = ROBOT
    robot.node = MagicMock()
    robot.api = api
    robot.map_name = LEVEL
    robot.transforms = {LEVEL: transform()}
    robot.position = None
    robot.battery_soc = 0.0
    robot.update_handle = MagicMock()
    robot.graph = make_graph(charger_level)
    robot.navigation_max_retries = 0
    robot.command_handle = make_command_handle(MagicMock())
    robot.timeout_grace_sec = 60.0
    robot._clock = lambda: 0.0
    robot._fault_seen = None
    robot._fault_seen_since = 0.0
    robot._fault_reported = None
    robot._fault_ticket = None
    robot._fault_execution = None
    robot._alert_lock = threading.Lock()
    robot.docked_not_charging_grace_sec = 5
    robot._docked_not_charging_since = None
    robot._docked_not_charging_alert_sent = False
    robot._send_rmf_web_alert = MagicMock()
    robot._dock_lock = threading.Lock()
    robot._dock_finished = False
    return robot


@pytest.fixture(autouse=True)
def reported_state(monkeypatch):
    monkeypatch.setattr(
        robot_module, 'rmf_easy', SimpleNamespace(RobotState=ReportedState))


def reported_position(robot):
    robot.update()
    state = robot.update_handle.update.call_args.args[0]
    return state.position


def assert_reported(position, expected_xy, yaw):
    assert position[0] == pytest.approx(expected_xy[0], abs=POSITION_TOLERANCE)
    assert position[1] == pytest.approx(expected_xy[1], abs=POSITION_TOLERANCE)
    assert position[2] == pytest.approx(yaw)


class DockReplay:
    def __init__(self, robot):
        self.robot = robot
        self.api = robot.api
        self.pending = list(REPLAY['events'])
        self.pose = None
        self.worker = threading.Thread(
            target=robot._run_dock_command,
            args=(DOCK, DockProcessContent(
                x=526, y=356, orientation_radians=3.112, dock_name=DOCK),
                MagicMock()),
            daemon=True)

    def play_until(self, t):
        while self.pending and self.pending[0]['t'] <= t:
            event = self.pending.pop(0)
            if 'status' in event:
                send_status(self.api, event['status'])
            if 'pose' in event:
                send_pose(self.api, event['pose'])
                self.pose = event['pose']
            if event.get('dock_end'):
                send_dock_end(self.api)

    def robot_point(self):
        return rmf_point(self.pose)


def start_replay():
    replay = DockReplay(make_robot(make_api()))
    replay.play_until(0.0)
    replay.worker.start()
    return replay


def test_every_tick_of_a_running_dock_reports_the_latest_robot_pose():
    replay = start_replay()

    for tick in range(math.ceil(DOCK_END_TIME)):
        replay.play_until(tick)
        position = reported_position(replay.robot)

        assert replay.worker.is_alive(), f'dock ended early at {tick} s'
        point = replay.robot_point()
        assert_reported(
            position, (point.x, point.y), point.orientation_radians)
    assert replay.robot.update_handle.update.call_count == \
        math.ceil(DOCK_END_TIME)
    replay.play_until(LAST_TIME)
    replay.worker.join(WORKER_JOIN_SECONDS)


def test_a_robot_docked_at_its_charger_is_reported_on_the_charger_waypoint():
    replay = start_replay()
    replay.play_until(DOCK_END_TIME)
    replay.worker.join(WORKER_JOIN_SECONDS)
    assert not replay.worker.is_alive()

    ticks = [DOCK_END_TIME] + list(range(
        math.ceil(DOCK_END_TIME), math.floor(LAST_TIME) + 1))
    for tick in ticks:
        replay.play_until(tick)
        position = reported_position(replay.robot)

        assert_reported(
            position, (CHARGER.x, CHARGER.y),
            replay.robot_point().orientation_radians)


@pytest.mark.parametrize(
    ('name', 'status', 'pose', 'charger_level', 'charger'),
    [
        ('first dock, docked', DOCKED, FIRST_DOCK, LEVEL, CHARGER),
        ('second dock, docked', DOCKED, SECOND_DOCK, LEVEL, CHARGER),
        ('second dock, charging', CHARGING, SECOND_DOCK, LEVEL, CHARGER),
        ('docked at another charger', DOCKED, DOCKED_AT_OTHER_CHARGER, LEVEL,
         OTHER_CHARGER),
        ('docking, no dock result yet', DOCKING, SECOND_DOCK, LEVEL, None),
        ('undocking', UNDOCKING, SECOND_DOCK, LEVEL, None),
        ('resting', RESTING, SECOND_DOCK, LEVEL, None),
        ('docked far from every charger', DOCKED, FAR_FROM_CHARGERS, LEVEL,
         None),
        ('charger on another level', DOCKED, SECOND_DOCK, OTHER_LEVEL, None),
    ])
def test_reported_position_by_robot_status(
        name, status, pose, charger_level, charger):
    api = make_api()
    robot = make_robot(api, charger_level)
    send_pose(api, pose)
    send_status(api, status)

    position = reported_position(robot)

    point = rmf_point(pose)
    expected = point if charger is None else charger
    assert_reported(position, (expected.x, expected.y), point.orientation_radians)


def test_the_robot_pose_is_reported_again_once_the_robot_undocks():
    replay = start_replay()
    replay.play_until(LAST_TIME)
    replay.worker.join(WORKER_JOIN_SECONDS)
    assert_reported(
        reported_position(replay.robot), (CHARGER.x, CHARGER.y),
        replay.robot_point().orientation_radians)

    send_status(replay.api, UNDOCKING)
    send_pose(replay.api, FIRST_DOCK)
    position = reported_position(replay.robot)

    point = rmf_point(FIRST_DOCK)
    assert_reported(position, (point.x, point.y), point.orientation_radians)


@pytest.mark.parametrize(
    ('name', 'status', 'charger'),
    [
        ('docking in progress', DOCKING, CHARGER),
        ('docking move', DOCKING_MOVE, None),
        ('docking paused', DOCKING_PAUSED, None),
        ('moving', RobotRuntimeStatusText.MOVING.value, None),
    ])
def test_reported_position_after_the_dock_result_by_robot_status(
        name, status, charger):
    api = make_api()
    robot = make_robot(api)
    robot._dock_finished = True
    send_pose(api, SECOND_DOCK)
    send_status(api, status)

    position = reported_position(robot)

    point = rmf_point(SECOND_DOCK)
    expected = point if charger is None else charger
    assert_reported(position, (expected.x, expected.y), point.orientation_radians)


def test_docking_again_after_the_robot_reported_docked_reports_the_robot_pose():
    api = make_api()
    robot = make_robot(api)
    robot._dock_finished = True
    send_pose(api, SECOND_DOCK)
    send_status(api, DOCKED)
    reported_position(robot)

    send_status(api, DOCKING)
    position = reported_position(robot)

    point = rmf_point(SECOND_DOCK)
    assert_reported(position, (point.x, point.y), point.orientation_radians)


def test_a_dock_result_before_any_robot_status_reports_the_charger():
    api = make_api()
    robot = make_robot(api)
    robot._dock_finished = True
    send_pose(api, SECOND_DOCK)

    position = reported_position(robot)

    assert_reported(
        position, (CHARGER.x, CHARGER.y),
        rmf_point(SECOND_DOCK).orientation_radians)


def test_the_adapter_keeps_the_real_pose_while_it_reports_the_charger():
    api = make_api()
    robot = make_robot(api)
    send_pose(api, SECOND_DOCK)
    send_status(api, DOCKED)

    reported_position(robot)

    point = rmf_point(SECOND_DOCK)
    assert (robot.position.x, robot.position.y) == \
        pytest.approx((point.x, point.y))
