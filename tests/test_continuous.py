from dataclasses import replace

from types import SimpleNamespace as Data

from aic.continuous import ContinuousTask, plan_route
from aic.geometry import RoutePath
from aic.params import SceneParams


def point(x, y):
    return Data(x=x, y=y)


def scene(points, roads=(), elements=()):
    return Data(route=[point(*p) for p in points], roads=roads, sub_scenes=elements)


def road(name, points, successors=()):
    return Data(id=name, successor_ids=successors, predecessor_ids=(),
                driving_type=Data(name="MOTOR_VEHICLE_ALLOWED"),
                lanes=[Data(path_points=[point(*p) for p in points])])


def test_route_gap_requires_continuous_sdk_lane_evidence():
    points = [(0, 0), (3, 0), (11, 0), (14, 0)]
    unrelated = road("unrelated", [(3, 4), (11, 4)])
    blocked = plan_route(scene(points, [unrelated]))
    assert blocked[0].path.length == 3
    assert blocked[0].unverified_gap == 8

    # The SDK provides a single lane with a continuous centerline across the gap.
    lane = road("connected", [(0, 0), (3, 0), (6, 1), (9, 1), (11, 0), (14, 0)])
    joined = plan_route(scene(points, [lane]))
    assert len(joined) == 1 and joined[0].unverified_gap is None
    assert (6, 1) in joined[0].path.pts


def test_adjacent_lanes_do_not_bridge_without_directional_topology():
    points = [(0, 0), (3, 0), (11, 0), (14, 0)]
    first = road("a", [(0, 0), (3, 0), (5, 0), (7, 0)])
    second = road("b", [(7, 0), (9, 0), (11, 0), (14, 0)])
    assert len(plan_route(scene(points, [first, second]))) == 2
    first.successor_ids = ("b",)
    assert len(plan_route(scene(points, [first, second]))) == 1


def packet(x, y, t, name, end, speed=1.0, time_limit=100.0):
    return Data(pose_gnss=Data(pos_x=x, pos_y=y, ori_z=0.0), main_vehicle=Data(speed=speed),
                scene_status=Data(used_time=t, sub_scene_name=name, end_point=end, time_limit=time_limit),
                traffic_light_groups=(), obstacles=())


def test_subscene_reset_is_not_a_completed_element_without_pose_evidence():
    points = [(i, 0) for i in range(21)]
    first = Data(name="a", start_point=point(0, 0), end_point=point(10, 0))
    second = Data(name="b", start_point=point(10, 0), end_point=point(20, 0))
    static = scene(points, elements=[first, second])
    task = ContinuousTask(RoutePath(points), first.end_point, SceneParams(), static=static)
    prior = task.frame_state(packet(0, 0, 99.98, "a", first.end_point), None)
    new_msg = packet(10, 0, 0.02, "b", second.end_point)
    current = task.frame_state(new_msg, (prior.v, prior.sim_t))
    out = task.step(new_msg, current, current.sim_t - prior.sim_t)
    assert current.sim_t > prior.sim_t
    assert not out.done
    assert task.acceptance["elements_completed"] == 0


def test_velocity_envelope_brakes_before_turn_but_does_not_cap_long_approach():
    straight = [(i, 0) for i in range(25)]
    corner = [(24, i) for i in range(1, 15)]
    points = straight + corner
    task = ContinuousTask(RoutePath(points), None, replace(SceneParams(), v_cruise=5.0), static=scene(points))
    assert task.planned_speed(0, 0) == 5.0
    assert task.planned_speed(0, 22) < 4.0

def test_same_element_clock_reset_freezes_last_trusted_projection():
    points = [(i, 0) for i in range(21)]
    first = Data(name="bend", start_point=point(0, 0), end_point=point(20, 0))
    task = ContinuousTask(RoutePath(points), first.end_point, SceneParams(), static=scene(points, elements=[first]))
    prev = None
    for i in range(11):
        frame = task.frame_state(packet(i, 0, 197.98 + 0.2 * i, "bend", first.end_point), prev)
        prev = frame.v, frame.sim_t
    reset = packet(0, 0, 0.0, "bend", first.end_point, speed=0.0)
    after = task.frame_state(reset, prev)
    assert after.s == frame.s == 10.0
    assert task.step(reset, after, after.sim_t - frame.sim_t).failure
    evidence = task.acceptance["pose_discontinuity"]
    assert evidence["clock_reset"] and evidence["jump_m"] == 10.0
    assert task.acceptance["elements_completed"] == 0


def test_ordered_advance_separates_checkpoint_boundary_and_score_evidence():
    points = [(i, 0) for i in range(11)]
    first = Data(name="a", start_point=point(0, 0), end_point=point(4, 0))
    second = Data(name="b", start_point=point(4, 0), end_point=point(10, 0))
    task = ContinuousTask(RoutePath(points), first.end_point, SceneParams(), static=scene(points, elements=[first, second]))
    entry = task.frame_state(packet(0, 0, 0.0, first.name, first.end_point), None)
    task.observe_boundary((), nearby_geometry=False)
    checkpoint = task.frame_state(packet(3, 0, 3.0, first.name, first.end_point), (entry.v, entry.sim_t))
    task.observe_boundary(("SOLID_LINE",), nearby_geometry=True)
    task.frame_state(packet(4, 0, 0.033, second.name, second.end_point), (checkpoint.v, checkpoint.sim_t))
    a, b = task.acceptance["element_evidence"]
    assert a["sdk_checkpoint_xy"] == [4, 0]
    assert a["closest_checkpoint_pose"]["checkpoint_distance_m"] == 1.0
    assert a["outcome"] == "sdk_advanced_after_checkpoint_proximity"
    assert a["clock_resets_in_element"] == 0 and a["exit"]["next_clock_reset"]
    assert a["hard_line_overlap_frames"] == {"SOLID_LINE": 1} and a["official_element_score"] is None
    assert b["hard_line_evidence"] == "unavailable" and b["hard_line_overlap_frames"] is None


def test_near_deadline_reset_is_a_failure_even_without_position_jump():
    points = [(i, 0) for i in range(21)]
    first = Data(name="bend", start_point=point(0, 0), end_point=point(20, 0))
    task = ContinuousTask(RoutePath(points), first.end_point, SceneParams(), static=scene(points, elements=[first]))
    before = task.frame_state(packet(2, 0, 99.98, first.name, first.end_point), None)
    msg = packet(0, 0, 0.0, first.name, first.end_point, speed=0.0)
    reset = task.frame_state(msg, (before.v, before.sim_t))
    assert task.step(msg, reset, reset.sim_t - before.sim_t).failure
    row = task.acceptance["element_evidence"][0]
    assert row["outcome"] == "timeout_reset_observed"
    assert row["first_clock_reset"]["sdk_time_before_s"] == 99.98
    assert row["sdk_time_limit_s"] == 100.0 and row["clock_resets_in_element"] == 1


def test_prolonged_stall_and_persistent_route_error_end_the_training_attempt():
    points = [(i, 0) for i in range(31)]
    first = Data(name="bend", start_point=point(0, 0), end_point=point(30, 0))
    static = scene(points, elements=[first])
    for y, seconds, expect in ((0.0, 21, "未取得"), (2.1, 2, "持续偏离")):
        task = ContinuousTask(RoutePath(points), first.end_point, SceneParams(), static=static)
        prev = None
        for i in range(seconds * 10):
            msg = packet(0, y, i / 10, first.name, first.end_point, speed=0.0)
            st = task.frame_state(msg, prev)
            out = task.step(msg, st, 0.1)
            prev = st.v, st.sim_t
            if out.failure:
                break
        assert expect in out.failure
        assert out.vc.gear.name == "PARKING"
        assert task.acceptance["elements_completed"] == 0
        assert expect in task.acceptance["element_evidence"][0]["candidate_failure"]
