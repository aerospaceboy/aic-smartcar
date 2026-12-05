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


def packet(x, y, t, name, end, speed=1.0):
    return Data(pose_gnss=Data(pos_x=x, pos_y=y, ori_z=0.0), main_vehicle=Data(speed=speed),
                scene_status=Data(used_time=t, sub_scene_name=name, end_point=end),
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
