import json
import sys
from pathlib import Path

import pytest

from lbrmf import constants, lionsbot, plan
from lbrmf.frame import MapFrame, Point
from lbrmf.geometry import Marker

TESTDATA = Path(__file__).resolve().parents[1] / "testdata" / "api"
ADAPTER_PACKAGE_ROOT = Path(__file__).resolve().parents[3] / "fleet_adapter"

SHARED = [
    ("APPROACH_MIN_METERS", plan.APPROACH_MIN_METERS),
    ("APPROACH_MAX_METERS", plan.APPROACH_MAX_METERS),
    ("APPROACH_TOLERANCE_RADIANS", plan.APPROACH_TOLERANCE_RADIANS),
    ("NEW_APPROACH_METERS", plan.NEW_APPROACH_METERS),
    ("APPROACH_POINT_SUFFIX", constants.APPROACH_POINT_SUFFIX),
    ("DOCK_MARKER", lionsbot.DOCK_MARKER),
]


def _adapter_docks():
    pytest.importorskip("nudged")
    sys.path.insert(0, str(ADAPTER_PACKAGE_ROOT))
    try:
        from fleet_adapter import RobotMapDocks
    finally:
        sys.path.remove(str(ADAPTER_PACKAGE_ROOT))
    return RobotMapDocks


def _robot_map():
    map_item = json.loads((TESTDATA / "r3scp_maps.json").read_text())["workSiteMaps"][0]
    markers = json.loads((TESTDATA / "r3scp_markers.json").read_text())
    return map_item, markers


def _without_approach_points(markers):
    return [item for item in markers if item["type"] == lionsbot.DOCK_MARKER]


def _setup_tool_approaches(map_item, markers):
    raw = map_item["frame"]
    frame = MapFrame(raw["resolution"], raw["originX"], raw["originY"], raw["width"], raw["height"])
    ours = tuple(
        Marker(
            item["name"],
            frame.to_pixels(Point(item["point"]["x"], item["point"]["y"])),
            item["angle"],
            item["type"] == lionsbot.DOCK_MARKER,
        )
        for item in markers
    )
    return {
        dock.name: plan.find_approach(dock, ours, frame.resolution)
        or plan.new_approach(dock, frame.resolution)
        for dock in ours
        if dock.dock
    }


@pytest.mark.parametrize(("name", "value"), SHARED, ids=[name for name, _ in SHARED])
def test_adapter_shares_the_approach_rule(name, value):
    assert getattr(_adapter_docks(), name) == value


@pytest.mark.parametrize(
    "select_markers",
    [list, _without_approach_points],
    ids=["named approach point", "no approach point"],
)
def test_adapter_finds_the_same_approach_point(select_markers):
    adapter = _adapter_docks()
    map_item, markers = _robot_map()
    markers = select_markers(markers)

    expected = _setup_tool_approaches(map_item, markers)
    docks = adapter.RobotMapDocks.from_api(map_item, markers).docks

    assert {dock.name for dock in docks} == set(expected)
    for dock in docks:
        approach = expected[dock.name]
        assert dock.approach.name == approach.name
        assert dock.approach.x == pytest.approx(approach.point.x)
        assert dock.approach.y == pytest.approx(approach.point.y)
        assert dock.approach.angle == pytest.approx(approach.angle)
