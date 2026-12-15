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

"""The docks of a robot map, each with the point the robot docks from.

A robot cannot reach the position of its dock with a plain move: it gets on
the dock only with the dock command, from the approach point. These are the
setup tool's rules (tools/lb_rmf_setup/lbrmf/plan.py), so that the adapter
finds the same approach point that the setup tool exported. A test in the
setup tool keeps the two the same.
"""

import math
from dataclasses import dataclass

from .utils.Coordinate import LionsbotCoord
from .utils.MapTransform import MapTransform

APPROACH_MIN_METERS = 0.3
APPROACH_MAX_METERS = 1.5
APPROACH_TOLERANCE_RADIANS = math.radians(15.0)
NEW_APPROACH_METERS = 0.7
APPROACH_POINT_SUFFIX = '_approach'
DOCK_MARKER = 'dock'
MAP_ID_FIELD = 'id'
# A charger waypoint farther from a dock than any approach point of the
# dock may be is not taken for that dock, so a config error cannot send the
# robot across the map to another dock.
CHARGER_DOCK_MAX_METERS = APPROACH_MAX_METERS
# A goal nearer to the dock than to its approach point cannot be meant for
# the approach point, so it can only be meant for the dock.
DOCK_REQUEST_SHARE_OF_APPROACH = 0.5
# A docked robot rests in front of its dock, about 0.5 to 0.7 m from the dock
# marker and from the charger waypoint on that marker.
DOCKED_ROBOT_MAX_METERS = 1.5


class RobotMapError(Exception):
    """The robot map cannot give its docks."""


class RobotMapUnavailableError(RobotMapError):
    """The robot map or its markers could not be read from the cloud."""


class MapWithoutFrameError(RobotMapError):
    """The robot map has no frame; the robot must sync the map again."""


class MalformedMarkersError(RobotMapError):
    """The markers of the robot map are not in the expected format."""


class _Field:
    FRAME = 'frame'
    RESOLUTION = 'resolution'
    ORIGIN_X = 'originX'
    ORIGIN_Y = 'originY'
    HEIGHT = 'height'
    NAME = 'name'
    MARKER_TYPE = 'type'
    ANGLE = 'angle'
    POINT = 'point'
    X = 'x'
    Y = 'y'


@dataclass(frozen=True)
class MapFrame:
    resolution: float
    origin_x: float
    origin_y: float
    height: float

    @classmethod
    def from_map(cls, map_data: dict) -> 'MapFrame':
        if not isinstance(map_data, dict):
            raise MapWithoutFrameError(map_data)
        frame = map_data.get(_Field.FRAME)
        if not frame:
            raise MapWithoutFrameError(map_data.get(_Field.NAME))
        try:
            map_frame = cls(
                float(frame[_Field.RESOLUTION]),
                float(frame[_Field.ORIGIN_X]),
                float(frame[_Field.ORIGIN_Y]),
                float(frame[_Field.HEIGHT]),
            )
        except (KeyError, TypeError, ValueError) as error:
            raise MapWithoutFrameError(map_data.get(_Field.NAME)) from error
        if map_frame.resolution <= 0:
            raise MapWithoutFrameError(map_data.get(_Field.NAME))
        return map_frame

    # Robot map pixel rows count down from the top; the frame's y counts up.
    def to_pixels(self, x: float, y: float) -> tuple[float, float]:
        return (
            (x - self.origin_x) / self.resolution,
            self.height - (y - self.origin_y) / self.resolution,
        )


@dataclass(frozen=True)
class Marker:
    name: str
    x: float
    y: float
    angle: float
    dock: bool

    def pose(self) -> LionsbotCoord:
        return LionsbotCoord(self.x, self.y, self.angle)

    def pixel_distance_to(self, x: float, y: float) -> float:
        return math.dist((self.x, self.y), (x, y))


@dataclass(frozen=True)
class RobotMapDock:
    marker: Marker
    approach: Marker

    @property
    def name(self) -> str:
        return self.marker.name


@dataclass(frozen=True)
class DockRequest:
    dock: RobotMapDock
    distance_meters: float


def _bearing(origin: Marker, target: Marker) -> float:
    """The robot map angle from origin to target. Map image rows count down."""
    return math.atan2(origin.y - target.y, target.x - origin.x)


def _faces(angle: float, expected: float) -> bool:
    return abs(MapTransform.wrap_orientation(angle - expected)) <= \
        APPROACH_TOLERANCE_RADIANS


def find_approach(
        dock: Marker,
        markers: tuple[Marker, ...],
        resolution: float) -> Marker | None:
    """The named point in front of the dock that faces it, the nearest one."""
    best = None
    for marker in markers:
        if marker.dock or marker.name == dock.name:
            continue
        meters = dock.pixel_distance_to(marker.x, marker.y) * resolution
        if not APPROACH_MIN_METERS <= meters <= APPROACH_MAX_METERS:
            continue
        if not _faces(_bearing(dock, marker), dock.angle):
            continue
        if not _faces(marker.angle, dock.angle + math.pi):
            continue
        if best is None or meters < best[0]:
            best = (meters, marker)
    return None if best is None else best[1]


def new_approach(dock: Marker, resolution: float) -> Marker:
    pixels = NEW_APPROACH_METERS / resolution
    return Marker(
        dock.name + APPROACH_POINT_SUFFIX,
        dock.x + pixels * math.cos(dock.angle),
        dock.y - pixels * math.sin(dock.angle),
        MapTransform.wrap_orientation(dock.angle + math.pi),
        dock=False,
    )


def _markers(markers_body, frame: MapFrame) -> tuple[Marker, ...]:
    markers = []
    try:
        for item in markers_body:
            point = item.get(_Field.POINT)
            if not point:
                continue
            name = item[_Field.NAME]
            if not isinstance(name, str) or not name:
                raise MalformedMarkersError(name)
            x, y = frame.to_pixels(
                float(point[_Field.X]), float(point[_Field.Y]))
            markers.append(Marker(
                name,
                x,
                y,
                float(item.get(_Field.ANGLE) or 0.0),
                dock=item.get(_Field.MARKER_TYPE) == DOCK_MARKER,
            ))
    except (KeyError, TypeError, ValueError, AttributeError) as error:
        raise MalformedMarkersError(str(error)) from error
    return tuple(markers)


@dataclass(frozen=True)
class RobotMapDocks:
    resolution: float
    docks: tuple[RobotMapDock, ...]

    @classmethod
    def from_api(cls, map_data: dict, markers_body) -> 'RobotMapDocks':
        frame = MapFrame.from_map(map_data)
        markers = _markers(markers_body, frame)
        docks = []
        for marker in markers:
            if not marker.dock:
                continue
            approach = find_approach(marker, markers, frame.resolution)
            if approach is None:
                approach = new_approach(marker, frame.resolution)
            docks.append(RobotMapDock(marker, approach))
        return cls(frame.resolution, tuple(docks))

    def _meters(self, dock: RobotMapDock, position: LionsbotCoord) -> float:
        pixels = dock.marker.pixel_distance_to(position.x, position.y)
        return pixels * self.resolution

    def _requests(self, position: LionsbotCoord) -> list[DockRequest]:
        return [
            DockRequest(dock, self._meters(dock, position))
            for dock in self.docks]

    def nearest(self, position: LionsbotCoord) -> DockRequest | None:
        return min(
            self._requests(position),
            key=lambda request: request.distance_meters,
            default=None)

    def named(self, name: str, position: LionsbotCoord) -> DockRequest | None:
        for dock in self.docks:
            if dock.name == name:
                return DockRequest(dock, self._meters(dock, position))
        return None

    def near(self, position: LionsbotCoord) -> DockRequest | None:
        """The nearest dock that the position is a request for, if any."""
        return min(
            (request for request in self._requests(position)
             if request.distance_meters < DOCK_REQUEST_SHARE_OF_APPROACH *
             self._meters(request.dock, request.dock.approach.pose())),
            key=lambda request: request.distance_meters,
            default=None)

    def docked_at(self, position: LionsbotCoord) -> DockRequest | None:
        """The dock that a docked robot at the position is on, if any."""
        request = self.nearest(position)
        if request is None or \
                request.distance_meters > DOCKED_ROBOT_MAX_METERS:
            return None
        return request
