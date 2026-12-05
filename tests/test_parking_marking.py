import math
from types import SimpleNamespace as Data

import pytest

from aic.geometry import RoutePath
from aic.params import SceneParams
from aic.parking_marking import ParkingMarkingAudit
from aic.parking_maneuver import AxleFootprint
from aic.parking_plan import PathSegment, VehicleFootprint
from aic.tasks import MarkingAuditParkTask, MarkingPastParkTask, ParkTask, build_task


def _lane(name, x, y0, y1, middle):
    def border(x, kind):
        return Data(type=Data(name=kind), path_points=[Data(x=x, y=y0), Data(x=x, y=y1)])

    return Data(id=name, width=4.0, path_points=[Data(x=x, y=y0), Data(x=x, y=y1)],
                left_border=border(middle, "MIDDLE_LINE"), right_border=border(x - 2.0, "DASH_LINE"))


def _road(name, lane, next_id=()):
    return Data(id=name, successor_ids=next_id, predecessor_ids=(),
                driving_type=Data(name="MOTOR_VEHICLE_ALLOWED"), lanes=[lane])


def _fixture():
    a = _road("arrival", _lane("our-a", -2, 35, 15, 0), ("parking",))
    b = _road("parking", _lane("our-b", -2, 15, -20, 0))
    other = _road("unrelated", _lane("opposite", -9, -20, 35, -8))
    scene = Data(roads=[a, b, other], sub_scenes=[Data(name="垂直车道泊车")])
    return scene, (-2.0, 30.0, -math.pi / 2), Data(x=-7, y=0), VehicleFootprint(4.814, 2.18)


def test_marking_uses_only_current_directed_chain_and_checks_both_approach_borders():
    scene, start, goal, body = _fixture()
    audit = ParkingMarkingAudit.bind(scene, start, goal, body)
    assert audit.evidence["road_lane_ids"] == [["arrival", "our-a"], ["parking", "our-b"]]
    assert audit.stopping_envelope_safe(body, start, 2.0, 1, on_approach=True)
    assert not audit.stopping_envelope_safe(body, (-3.5, 10, -math.pi / 2), 0.0, 1, on_approach=True)
    assert not audit.stopping_envelope_safe(body, (3.0, 10, -math.pi / 2), 0.0, 1, on_approach=False)
    # Side markings of unrelated roads are not turned into maneuver restrictions.
    assert audit.stopping_envelope_safe(body, (-9.0, 10, -math.pi / 2), 0.0, 1, on_approach=False)


def test_missing_successor_metadata_cannot_be_replaced_by_matching_coordinates():
    scene, start, goal, body = _fixture()
    scene.roads[0].successor_ids = ()
    with pytest.raises(ValueError, match="后继车道缺失"):
        ParkingMarkingAudit.bind(scene, start, goal, body)


def test_marking_rejects_swept_arches_before_ego_center_reaches_line():
    scene, start, goal, body = _fixture()
    audit = ParkingMarkingAudit.bind(scene, start, goal, body)
    axle = AxleFootprint(body, 1.45)
    violating = PathSegment("D", math.inf, 5.0, (-6, 1, 0), (-1, 1, 0), 0.0)
    safe = PathSegment("R", math.inf, 2.0, (-6, 1, 0), (-8, 1, 0), 0.0)
    assert not audit.path_safe([violating], axle)
    assert audit.path_safe([safe], axle)
    assert audit.evidence["line_safe_paths"] == 1


def test_marking_candidate_is_explicit_and_default_park_task_is_untouched():
    scene, _, goal, _ = _fixture()
    path = RoutePath([(-2, 30), (-2, 0)])
    assert type(build_task("chunzhichedaoboche", path, goal, SceneParams(), static=scene)) is ParkTask
    explicit = build_task("park-marking-audit", path, goal, SceneParams(), static=scene)
    assert isinstance(explicit, MarkingAuditParkTask)


def test_explicit_past_trial_uses_near_same_direction_side_edge_only():
    scene, start, goal, body = _fixture()
    edge_lane = _lane("same-direction-side", -6, 15, -20, -4)
    edge_lane.right_border.type.name = "SIDE_LINE"
    scene.roads[1].lanes.append(edge_lane)
    opposing = _lane("opposing-side", -12, -20, 15, -10)
    opposing.right_border.type.name = "SIDE_LINE"
    scene.roads[1].lanes.append(opposing)
    audit = ParkingMarkingAudit.bind(scene, start, goal, body)
    audit.include_same_direction_side_edges(goal)
    assert audit.evidence["parking_side_sources"] == [("parking", "same-direction-side")]
    pose = -7.0, 0.0, 0.0
    assert not audit.pose_safe(body.corners(*pose), body, pose, on_approach=False, margin=0.15)


def test_past_candidate_requires_independent_calibration_for_continuous_element():
    static, start, goal, _ = _fixture()
    element = Data(name="垂直车道泊车", end_point=goal)
    static.sub_scenes = [Data(name="车辆直行"), element]
    path = RoutePath([(-2, 30), (-2, -15)])
    no_calibration = MarkingPastParkTask(path, goal, SceneParams(), static=static, active_element=element)
    assert no_calibration.marking_failure
    selected = MarkingPastParkTask(path, goal, SceneParams(), static=static, active_element=element, stop_past_m=4.0)
    assert selected._scene_matches(Data(scene_status=Data(sub_scene_name=element.name, end_point=goal)))
    assert not selected._scene_matches(Data(scene_status=Data(sub_scene_name="车辆直行", end_point=goal)))
