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

"""Unit tests for a move that ends on a dock of the robot map."""

import math
import threading
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
import requests
import yaml

from ..enums.enums import CommandKind
from ..enums.enums import CommandResult
from ..enums.enums import CommandState
from ..enums.enums import RobotRuntimeStatusText
from ..LionsbotRobot import LionsbotRobot
from ..LionsbotRobot import ROBOT_MAP_READ_RETRY_SECONDS
from ..RobotClientAPI import RobotAPI
from ..RobotMapDocks import MalformedMarkersError
from ..RobotMapDocks import MapWithoutFrameError
from ..RobotMapDocks import NEW_APPROACH_METERS
from ..RobotMapDocks import RobotMapDocks
from ..utils import constants
from ..utils.Coordinate import LionsbotCoord
from ..utils.MapTransform import MapTransform

FIXTURE = yaml.safe_load(
    (Path(__file__).parent / 'fixtures' / 'robot_map_docks.yaml').read_text())
MAPS = FIXTURE['maps']
RESOLUTION = FIXTURE['frame']['resolution']
ROBOT = 'R3VAC-B00000'
CHARGER_INDEX = 5
OTHER_INDEX = 9
LEVELS = {name: name for name in MAPS}
ROBOT_MAP_LEVELS = {name: '' for name in MAPS}
ROBOT_MAP_LEVELS.update({
    name: robot_map['map']['level'] for name, robot_map in MAPS.items()
    if isinstance(robot_map['map'], dict)})
L13 = 'L13'
L13_DOCK = 'L13_charger'
L13_APPROACH = 'location_770'
L13_MAP_ID = MAPS[L13]['map']['id']
SITE_L13 = 'site_l13'
# The goal pixels and heading of a plain move that RMF sent 5 cm from
# L13_charger.
INCIDENT_GOAL = LionsbotCoord(526, 355, 0.017145444723059455)
# A goal on the dock of the maps whose docks cannot be read.
UNREADABLE_DOCK_GOAL = LionsbotCoord(400, 300, 0.0)
ON_DOCK_STATUSES = [
    ('docked', RobotRuntimeStatusText.DOCKED.value),
    ('charging', RobotRuntimeStatusText.CHARGING.value),
]
# Where a docked robot rests: on the dock marker, or in front of it as the
# robot reported after two docks at the charger of the site level.
DOCKED_POSES = yaml.safe_load(
    (Path(__file__).parent / 'fixtures' / 'dock_replay.yaml').read_text()
)['docked_poses']
SITE_L13_DOCKED_POSITIONS = [('on the dock marker', None)] + [
    (name, LionsbotCoord(x, y, math.radians(heading)))
    for name, (x, y, heading) in sorted(DOCKED_POSES.items())]


class FakeClock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


def marker(map_name, marker_name):
    item = next(
        item for item in MAPS[map_name]['markers']
        if item.get('name') == marker_name)
    x, y = (float(value) for value in item['coordinates'].split())
    return LionsbotCoord(x, y, item['angle'])


def transform():
    pytest.importorskip('nudged')
    return MapTransform.compute(
        tx_meters=0.0,
        ty_meters=0.0,
        rotation_in_radians=0.0,
        lbmap_translation_scale_factor=RESOLUTION,
        level_tx_pixels=0.0,
        level_ty_pixels=0.0,
        floorplan_scale_meters_per_pixel=RESOLUTION)


def destination(level, goal, graph_index=OTHER_INDEX, dock=None):
    goal_rmf = transform().robot_to_rmf_meters(goal)
    return SimpleNamespace(
        map=level,
        position=[goal_rmf.x, goal_rmf.y, goal_rmf.orientation_radians],
        graph_index=graph_index,
        name='',
        dock=dock,
        inside_lift=None,
    )


def make_robot(position=LionsbotCoord(300, 200, 0.0), status=None):
    robot = LionsbotRobot.__new__(LionsbotRobot)
    robot.name = ROBOT
    robot.map_name = L13
    robot.robot_map_names = dict(LEVELS)
    robot.robot_map_levels = dict(ROBOT_MAP_LEVELS)
    robot.transforms = {level: transform() for level in LEVELS}
    robot.charger_waypoint_index = CHARGER_INDEX
    robot.navigation_max_retries = 0
    robot._robot_map_docks = {}
    robot._lift_in_use = None
    robot._robot_map_read_retry_at = {}
    robot._clock = FakeClock()
    robot._dock_lock = threading.Lock()
    robot.graph = SimpleNamespace(all_known_lifts=[])
    robot.node = MagicMock()
    robot.command_handle = MagicMock()
    robot._execution_is_active = MagicMock(return_value=True)
    robot._prepare_map = MagicMock(return_value=True)
    robot._ensure_undocked = MagicMock(return_value=True)
    robot._wait_until_ready = MagicMock(return_value=True)
    robot._sleep = MagicMock(return_value=True)
    robot._finish_execution = MagicMock()
    robot._fail_execution = MagicMock()
    robot._dock_worker = MagicMock()
    robot.api = MagicMock()
    robot.api.position.return_value = position
    robot.api.get_robot_status.return_value = status or {
        'status': RobotRuntimeStatusText.RESTING.value}
    robot.api.get_map.side_effect = (
        lambda map_name, robot_encoding_id, map_level:
            MAPS[map_name]['map'])
    robot.api.get_map_markers.side_effect = markers_of
    robot.api.send_navigation_command.return_value = True
    robot.api.navigate_robot.return_value = CommandResult.SUCCESS
    robot.api.send_docking_command.return_value = True
    robot.api.dock_robot.return_value = CommandResult.SUCCESS
    return robot


def markers_of(map_id):
    return next(
        robot_map['markers'] for robot_map in MAPS.values()
        if isinstance(robot_map['map'], dict)
        and robot_map['map']['id'] == map_id)


def run_move(robot, move_destination):
    execution = MagicMock()
    robot._run_command_event(SimpleNamespace(
        kind=CommandKind.P2P,
        destination=move_destination,
        execution=execution,
        description=None))
    return execution


def sent_moves(robot):
    return [
        (round(call.args[1].x), round(call.args[1].y),
         call.args[1].orientation_radians, call.args[2])
        for call in robot.api.send_navigation_command.call_args_list]


def sent_docks(robot):
    return [
        (call.kwargs['content'].name,
         round(call.kwargs['content'].x),
         round(call.kwargs['content'].y),
         call.kwargs['content'].heading)
        for call in robot.api.send_docking_command.call_args_list]


def assert_sent(robot, expected_moves, expected_docks):
    moves = sent_moves(robot)
    assert [move[:2] for move in moves] == \
        [move[:2] for move in expected_moves]
    for move, expected in zip(moves, expected_moves):
        assert move[2] == pytest.approx(expected[2], abs=1e-6)
        assert move[3] == expected[3]
    docks = sent_docks(robot)
    assert [dock[:3] for dock in docks] == \
        [dock[:3] for dock in expected_docks]
    for dock, expected in zip(docks, expected_docks):
        assert dock[3] == pytest.approx(expected[3], abs=1e-6)


@dataclass(frozen=True)
class MoveCase:
    name: str
    level: str
    goal: LionsbotCoord
    graph_index: int
    moves: list
    docks: list


def approach_then_dock(level, dock_name, approach_name):
    approach = marker(level, approach_name)
    dock = marker(level, dock_name)
    return (
        [(round(approach.x), round(approach.y),
          approach.orientation_radians, level)],
        [(dock_name, round(dock.x), round(dock.y), dock.orientation_radians)],
    )


def plain_move(level, goal):
    move = (round(goal.x), round(goal.y), goal.orientation_radians, level)
    return [move], []


def no_approach_case():
    dock = marker('no_approach', 'dock_alone')
    pixels = NEW_APPROACH_METERS / RESOLUTION
    moves = [(
        round(dock.x + pixels * math.cos(dock.orientation_radians)),
        round(dock.y - pixels * math.sin(dock.orientation_radians)),
        MapTransform.wrap_orientation(dock.orientation_radians + math.pi),
        'no_approach')]
    docks = [('dock_alone', round(dock.x), round(dock.y),
              dock.orientation_radians)]
    return MoveCase(
        'a dock with no approach point gets one in front of it',
        'no_approach', LionsbotCoord(400, 301, -1.5), OTHER_INDEX,
        moves, docks)


HALF_METER_GOAL = LionsbotCoord(516, 356, 0.0)
# 5 m from L13_charger, beyond the farthest approach point of a dock.
FAR_CHARGER_GOAL = LionsbotCoord(626, 356, 0.0)
CHARGER_GOAL = LionsbotCoord(540, 356, 0.0)
TWO_DOCKS_GOAL = LionsbotCoord(204, 300, 0.0)

MOVE_CASES = [
    MoveCase(
        'a plain move 5 cm from the dock',
        L13, INCIDENT_GOAL, OTHER_INDEX,
        *approach_then_dock(L13, L13_DOCK, L13_APPROACH)),
    MoveCase(
        'a plain move 5 cm from the site dock',
        SITE_L13, INCIDENT_GOAL, OTHER_INDEX,
        *approach_then_dock(SITE_L13, L13_DOCK, L13_APPROACH)),
    MoveCase(
        "the robot's charger waypoint 5 cm from the site dock",
        SITE_L13, INCIDENT_GOAL, CHARGER_INDEX,
        *approach_then_dock(SITE_L13, L13_DOCK, L13_APPROACH)),
    MoveCase(
        'a goal 0.5 m from the site dock stays a plain move',
        SITE_L13, HALF_METER_GOAL, OTHER_INDEX,
        *plain_move(SITE_L13, HALF_METER_GOAL)),
    MoveCase(
        "the robot's charger waypoint, 0.7 m from the dock",
        L13, CHARGER_GOAL, CHARGER_INDEX,
        *approach_then_dock(L13, L13_DOCK, L13_APPROACH)),
    MoveCase(
        'the approach point stays a plain move',
        L13, marker(L13, L13_APPROACH), OTHER_INDEX,
        *plain_move(L13, marker(L13, L13_APPROACH))),
    MoveCase(
        'a goal 0.5 m from the dock stays a plain move',
        L13, HALF_METER_GOAL, OTHER_INDEX,
        *plain_move(L13, HALF_METER_GOAL)),
    MoveCase(
        'a goal far from any dock stays a plain move',
        L13, marker(L13, 'L13_start'), OTHER_INDEX,
        *plain_move(L13, marker(L13, 'L13_start'))),
    MoveCase(
        'two docks near the goal: the nearer one',
        'two_docks', TWO_DOCKS_GOAL, OTHER_INDEX,
        *approach_then_dock('two_docks', 'dock_west', 'west_approach')),
    no_approach_case(),
    MoveCase(
        'the charger waypoint 5 m from any dock stays a plain move',
        L13, FAR_CHARGER_GOAL, CHARGER_INDEX,
        *plain_move(L13, FAR_CHARGER_GOAL)),
    MoveCase(
        'the charger waypoint on a map with no dock stays a plain move',
        'no_dock', CHARGER_GOAL, CHARGER_INDEX,
        *plain_move('no_dock', CHARGER_GOAL)),
    MoveCase(
        'a map without a frame stays a plain move',
        'no_frame', UNREADABLE_DOCK_GOAL, CHARGER_INDEX,
        *plain_move('no_frame', UNREADABLE_DOCK_GOAL)),
    MoveCase(
        'a frame with a zero resolution stays a plain move',
        'zero_resolution', UNREADABLE_DOCK_GOAL, CHARGER_INDEX,
        *plain_move('zero_resolution', UNREADABLE_DOCK_GOAL)),
    MoveCase(
        'a dock with a null name stays a plain move',
        'null_name', UNREADABLE_DOCK_GOAL, CHARGER_INDEX,
        *plain_move('null_name', UNREADABLE_DOCK_GOAL)),
    MoveCase(
        'a dock with a number for its name stays a plain move',
        'number_name', UNREADABLE_DOCK_GOAL, CHARGER_INDEX,
        *plain_move('number_name', UNREADABLE_DOCK_GOAL)),
    MoveCase(
        'a malformed marker stays a plain move',
        'malformed', UNREADABLE_DOCK_GOAL, CHARGER_INDEX,
        *plain_move('malformed', UNREADABLE_DOCK_GOAL)),
]


@pytest.mark.parametrize('case', MOVE_CASES, ids=lambda case: case.name)
def test_move_near_a_dock(case):
    robot = make_robot()

    execution = run_move(
        robot, destination(case.level, case.goal, case.graph_index))

    assert_sent(robot, case.moves, case.docks)
    if case.docks:
        robot.command_handle.set_state.assert_called_with(
            execution, CommandState.DOCKING)
    robot._finish_execution.assert_called_once_with(execution)
    robot._fail_execution.assert_not_called()
    robot._dock_worker.assert_not_called()


@dataclass(frozen=True)
class DockLaneCase:
    name: str
    level: str
    dock: str
    moves: list
    docks: list
    dock_worker: bool


UNKNOWN_DOCK = 'unknown_charger'

DOCK_LANE_CASES = [
    DockLaneCase(
        'the site dock lane docks from the approach point',
        SITE_L13, L13_DOCK,
        *approach_then_dock(SITE_L13, L13_DOCK, L13_APPROACH), False),
    DockLaneCase(
        'a dock lane docks from the approach point',
        L13, L13_DOCK,
        *approach_then_dock(L13, L13_DOCK, L13_APPROACH), False),
    DockLaneCase(
        'a dock not on the robot map keeps the lane path',
        L13, UNKNOWN_DOCK, *plain_move(L13, INCIDENT_GOAL), True),
    DockLaneCase(
        'a dock lane on a map without a frame keeps the lane path',
        'no_frame', L13_DOCK, *plain_move('no_frame', INCIDENT_GOAL), True),
]


@pytest.mark.parametrize('case', DOCK_LANE_CASES, ids=lambda case: case.name)
def test_dock_lane(case):
    robot = make_robot()
    lane_destination = destination(
        case.level, INCIDENT_GOAL, CHARGER_INDEX, dock=case.dock)

    execution = run_move(robot, lane_destination)

    assert_sent(robot, case.moves, case.docks)
    robot._fail_execution.assert_not_called()
    if case.dock_worker:
        robot._dock_worker.assert_called_once_with(
            case.dock, 'navigate(destination.dock)', lane_destination,
            execution)
        robot._finish_execution.assert_not_called()
    else:
        robot._dock_worker.assert_not_called()
        robot.command_handle.set_state.assert_called_with(
            execution, CommandState.DOCKING)
        robot._finish_execution.assert_called_once_with(execution)


def test_dock_lane_info_line_names_the_lane_and_the_dock():
    robot = make_robot()

    run_move(robot, destination(
        SITE_L13, INCIDENT_GOAL, CHARGER_INDEX, dock=L13_DOCK))

    info = robot.node.get_logger().info
    lines = [call.args[0] for call in info.call_args_list
             if 'm from dock' in call.args[0]]
    assert len(lines) == 1
    assert f'on a dock lane ends 0.05 m from dock [{L13_DOCK}]' in lines[0]
    assert L13_APPROACH in lines[0]


def test_one_info_line_names_the_dock_and_the_distance():
    robot = make_robot()

    run_move(robot, destination(L13, INCIDENT_GOAL))

    info = robot.node.get_logger().info
    lines = [call.args[0] for call in info.call_args_list
             if 'm from dock' in call.args[0]]
    assert len(lines) == 1
    assert f'0.05 m from dock [{L13_DOCK}]' in lines[0]
    assert L13_APPROACH in lines[0]


def test_far_charger_waypoint_warning_names_the_nearest_dock():
    robot = make_robot()

    run_move(robot, destination(L13, FAR_CHARGER_GOAL, CHARGER_INDEX))

    warning = robot.node.get_logger().warning
    lines = [call.args[0] for call in warning.call_args_list
             if 'charger waypoint' in call.args[0]]
    assert len(lines) == 1
    assert f'5.00 m from dock [{L13_DOCK}]' in lines[0]


@pytest.mark.parametrize(('name', 'status'), ON_DOCK_STATUSES)
def test_robot_already_on_that_dock_stays_on_it(name, status):
    robot = make_robot(
        position=marker(L13, L13_DOCK), status={'status': status})

    execution = run_move(robot, destination(L13, INCIDENT_GOAL))

    robot.api.send_navigation_command.assert_not_called()
    robot.api.send_docking_command.assert_not_called()
    robot._ensure_undocked.assert_not_called()
    robot._finish_execution.assert_called_once_with(execution)


@pytest.mark.parametrize(
    ('place', 'position'), SITE_L13_DOCKED_POSITIONS)
@pytest.mark.parametrize(('name', 'status'), ON_DOCK_STATUSES)
def test_robot_already_on_the_dock_of_a_dock_lane_stays_on_it(
        name, status, place, position):
    robot = make_robot(
        position=position or marker(SITE_L13, L13_DOCK),
        status={'status': status})
    robot.map_name = SITE_L13

    execution = run_move(robot, destination(
        SITE_L13, INCIDENT_GOAL, CHARGER_INDEX, dock=L13_DOCK))

    robot.api.send_navigation_command.assert_not_called()
    robot.api.send_docking_command.assert_not_called()
    robot._ensure_undocked.assert_not_called()
    robot._dock_worker.assert_not_called()
    robot._finish_execution.assert_called_once_with(execution)


def test_robot_docked_on_another_level_moves_to_the_dock():
    robot = make_robot(
        position=marker(L13, L13_DOCK),
        status={'status': RobotRuntimeStatusText.DOCKED.value})
    robot.map_name = 'two_docks'

    run_move(robot, destination(L13, INCIDENT_GOAL))

    robot._ensure_undocked.assert_called()
    assert [dock[0] for dock in sent_docks(robot)] == [L13_DOCK]


def test_robot_map_docks_are_read_once_per_map():
    robot = make_robot()

    run_move(robot, destination(L13, INCIDENT_GOAL))
    run_move(robot, destination(L13, INCIDENT_GOAL))

    robot.api.get_map_markers.assert_called_once_with(L13_MAP_ID)


@pytest.mark.parametrize(
    ('name', 'api_call', 'error'),
    [
        ('the map list has another format', 'get_map', KeyError('id')),
        ('the map list is not JSON', 'get_map', ValueError('not JSON')),
        ('the markers are not JSON', 'get_map_markers',
         ValueError('not JSON')),
        ('the cloud read fails another way', 'get_map_markers',
         requests.exceptions.RequestException('read failed')),
    ])
def test_a_read_that_raises_stays_a_plain_move(name, api_call, error):
    robot = make_robot()
    getattr(robot.api, api_call).side_effect = error

    execution = run_move(robot, destination(L13, INCIDENT_GOAL))

    assert sent_moves(robot) == plain_move(L13, INCIDENT_GOAL)[0]
    robot.api.send_docking_command.assert_not_called()
    robot.node.get_logger().warning.assert_called()
    robot._finish_execution.assert_called_once_with(execution)


def test_a_robot_map_that_cannot_give_its_docks_is_read_once():
    robot = make_robot()

    run_move(robot, destination('malformed', UNREADABLE_DOCK_GOAL))
    run_move(robot, destination('malformed', UNREADABLE_DOCK_GOAL))

    robot.api.get_map_markers.assert_called_once_with('map-malformed')


def test_a_failed_read_is_tried_again_after_the_retry_interval():
    robot = make_robot()
    robot.api.get_map_markers.side_effect = [None, markers_of(L13_MAP_ID)]

    run_move(robot, destination(L13, INCIDENT_GOAL))
    run_move(robot, destination(L13, INCIDENT_GOAL))
    assert sent_docks(robot) == []
    assert robot.api.get_map_markers.call_count == 1
    robot._clock.now += ROBOT_MAP_READ_RETRY_SECONDS
    run_move(robot, destination(L13, INCIDENT_GOAL))

    assert robot.api.get_map_markers.call_count == 2
    assert [dock[0] for dock in sent_docks(robot)] == [L13_DOCK]


@pytest.mark.parametrize(
    ('level', 'error'),
    [
        ('no_frame', MapWithoutFrameError),
        ('zero_resolution', MapWithoutFrameError),
        ('map_not_mapping', MapWithoutFrameError),
        ('null_name', MalformedMarkersError),
        ('number_name', MalformedMarkersError),
        ('malformed', MalformedMarkersError),
    ])
def test_robot_map_that_cannot_give_its_docks(level, error):
    with pytest.raises(error):
        RobotMapDocks.from_api(MAPS[level]['map'], MAPS[level]['markers'])


@pytest.mark.parametrize('level', [L13, 'two_docks', 'no_approach'])
def test_marker_pixels_match_the_api_coordinates(level):
    docks = RobotMapDocks.from_api(MAPS[level]['map'], MAPS[level]['markers'])

    for dock in docks.docks:
        expected = marker(level, dock.name)
        assert dock.marker.x == pytest.approx(expected.x)
        assert dock.marker.y == pytest.approx(expected.y)


@dataclass(frozen=True)
class DockedAtCase:
    name: str
    level: str
    position: LionsbotCoord
    dock: str | None


DOCKED_AT_CASES = [
    DockedAtCase(
        'a robot on the dock marker is on that dock',
        L13, marker(L13, L13_DOCK), L13_DOCK),
    *(DockedAtCase(
        f'a robot docked as after the {place} is on that dock',
        SITE_L13, position, L13_DOCK)
      for place, position in SITE_L13_DOCKED_POSITIONS if position),
    DockedAtCase(
        'a robot docked 0.6 m from a dock with a 0.35 m approach is on it',
        'short_approach', LionsbotCoord(412, 300, math.pi), 'dock_short'),
    DockedAtCase(
        'a robot docked in front of the east dock of two is on that dock',
        'two_docks', LionsbotCoord(222, 300, math.pi), 'dock_east'),
    DockedAtCase(
        'a robot 2 m from the dock is on no dock',
        'short_approach', LionsbotCoord(440, 300, math.pi), None),
    DockedAtCase(
        'a robot on a map with no dock is on no dock',
        'no_dock', marker('no_dock', 'L4_start'), None),
]


@pytest.mark.parametrize('case', DOCKED_AT_CASES, ids=lambda case: case.name)
def test_dock_that_a_docked_robot_is_on(case):
    docks = RobotMapDocks.from_api(
        MAPS[case.level]['map'], MAPS[case.level]['markers'])

    request = docks.docked_at(case.position)

    assert (request and request.dock.name) == case.dock


def test_markers_come_from_the_map_markers_endpoint():
    api = RobotAPI.__new__(RobotAPI)
    api._get_json_with_auth_retry = MagicMock(return_value=[])

    assert api.get_map_markers(L13_MAP_ID) == []
    api._get_json_with_auth_retry.assert_called_once_with(
        f'{constants.OPEN_API_PREFIX}/robot/map/{L13_MAP_ID}/markers')
