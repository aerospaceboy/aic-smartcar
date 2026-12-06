from types import SimpleNamespace as Data

from metacar import GearMode, ObstacleType, TrafficLightState, VehicleControl

from aic.continuous import ContinuousTask
from aic.controller import VehicleState
from aic.geometry import RoutePath
from aic.l5_junction_survey import L5GuardedJunctionSurvey
from aic.params import SceneParams
from aic.tasks import TaskOutput


def _point(x, y=0):
    return Data(x=x, y=y, z=0)


def _road(road_id, lane_id, left, right, *, predecessor=(), successor=(), stop=False):
    def border(kind, offset):
        return Data(type=Data(name=kind), path_points=[_point(left, offset), _point(right, offset)])

    lane = Data(id=lane_id, width=4.0, path_points=[_point(left), _point(right)],
                left_border=border("MIDDLE_LINE", 2), right_border=border("SIDE_LINE", -2))
    return Data(id=road_id, lanes=[lane], driving_type=Data(name="MOTOR_VEHICLE_ALLOWED"),
                predecessor_ids=predecessor, successor_ids=successor,
                stop_line=[_point(right, -2), _point(right, 2)] if stop else [])


def _fixture(tmp_path, monkeypatch):
    monkeypatch.delenv("AIC_SIGNAL25_PHASE_CAPTURE", raising=False)
    elements = [Data(name=f"earlier-{i}", start_point=_point(i * 30), end_point=_point((i + 1) * 30))
                for i in range(4)]
    elements.extend([Data(name="环形转弯", start_point=_point(120), end_point=_point(159)),
                     Data(name="绿灯禁行", start_point=_point(160), end_point=_point(300))])
    points = [_point(x) for x in range(0, 301)]
    roads = [_road("in", "in-1", 150, 230, successor=("out",), stop=True),
             _road("out", "out-1", 260, 315, predecessor=("in",))]
    static = Data(roads=roads, route=points, sub_scenes=elements)
    route = RoutePath.from_route(points)
    task = ContinuousTask(route, elements[0].end_point, SceneParams(v_cruise=4.8), static=static)
    task.observed_index = task.element_index = 4
    task.elements_completed = {0, 1, 2, 3}
    probe = L5GuardedJunctionSurvey()
    probe.configure_capture(tmp_path, {"roads": []}, lambda *_: None)
    calls = []
    api = Data(skip_level=lambda: calls.append("skip"), retry_level=lambda: calls.append("retry"),
               get_scene_static_data=lambda: static)

    def frame(t, index, clock, x, *, failure="", gear=GearMode.PARKING, speed=0.0,
              real_trajectory=False, phase=None, blocked_exit=False):
        car = Data(gear=gear, speed=speed, throttle=0.0, brake=1.0, length=4.814, width=2.18)
        element = elements[index]
        status = Data(sub_scene_name=element.name, end_point=element.end_point, used_time=clock, time_limit=200.0)
        lights = [] if phase is None else [Data(id="g", traffic_lights=[Data(id="l", road_id="in", position=_point(230),
                       left_state=TrafficLightState.RED, right_state=TrafficLightState.RED, straight_state=phase,
                       left_remaining_time=10.0, right_remaining_time=10.0, straight_remaining_time=10.0)])]
        obstacle = Data(id=1, type=ObstacleType.CAR, pos_x=262.0, pos_y=0.0, pos_z=0.0, ori_z=0.0,
                        ori_x=0.0, ori_y=0.0, length=4.0, width=2.0, height=1.5,
                        vel_x=0.0, vel_y=0.0, vel_z=0.0)
        msg = Data(main_vehicle=car, scene_status=status, trajectory=[_point(x + i) for i in range(9)] if real_trajectory else [],
                   pose_gnss=Data(pos_x=x, pos_y=0), traffic_light_groups=lights,
                   obstacles=[obstacle] if blocked_exit else [], sensor=Data(ego_rgb_cams=[]))
        state = VehicleState(x, 0, 0, 0, speed, 0, x, 0, 70, 600 + t)
        normal = TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=.05), failure=failure)
        out = probe.step(api, task, msg, state, normal, now=t, sdk_running=True)
        probe.observe_camera(msg, [])
        return out

    return probe, task, calls, frame


def test_l5_requires_actual_ring_timeout_and_prior_checkpoints(tmp_path, monkeypatch):
    probe, task, calls, frame = _fixture(tmp_path, monkeypatch)
    frame(0.0, 4, 1.0, 122, failure="different refusal")
    out = frame(.2, 4, 1.2, 122, failure="different refusal")
    assert out.failure and not calls and probe.evidence["state"] == "ineligible"
    assert task.elements_completed == {0, 1, 2, 3}


def test_l5_one_skip_reentry_then_gated_signal_wait_with_no_crossing(tmp_path, monkeypatch):
    probe, task, calls, frame = _fixture(tmp_path, monkeypatch)
    task.element_records[4].timeout_observed = True
    frame(0.0, 4, 1.0, 122, failure="observed SDK timeout")
    frame(.2, 4, 1.2, 122, failure="observed SDK timeout")
    assert calls == ["skip"]
    probe.record_control_sent()
    frame(.25, 5, 0.0, 122)  # Name changes before relocation and valid trajectory.
    out = frame(.65, 5, .4, 161)
    assert out.vc.gear is GearMode.PARKING and not probe.evidence["driving_resumed"]
    out = frame(.75, 5, .5, 161, real_trajectory=True)
    assert out.vc.gear is GearMode.PARKING and probe.owns_control
    assert probe.evidence["junction_site"]["receiving_road_lane"] == ["out", "out-1"]

    first = frame(.80, 5, .55, 161)
    ack = frame(.90, 5, .65, 161, gear=GearMode.DRIVE)
    assert first.vc.gear is GearMode.DRIVE and first.vc.throttle == ack.vc.throttle == 0
    out = frame(.95, 5, .70, 161, gear=GearMode.DRIVE)
    assert out.v_target == 2.8 and not out.failure
    live_speed_near_line = VehicleState(226.1, 0, 0, 0, 2.8, 0, 66.1, 0, 73.9, 602)
    assert not probe._stopping_envelope_clear(Data(obstacles=[]), live_speed_near_line, (226.1, 0, 0))
    t = 2.0
    for x in range(162, 227, 2):
        out = frame(t, 5, t, x, gear=GearMode.DRIVE, speed=1.0)
        assert not out.failure
        t += 1.0
    out = frame(t, 5, t, 226.1, phase=TrafficLightState.GREEN, blocked_exit=True)
    assert out.vc.gear is GearMode.PARKING and out.vc.throttle == 0 and not out.done
    out = frame(t + 25.1, 5, t + 25.1, 226.1, phase=TrafficLightState.GREEN)
    assert out.vc.gear is GearMode.PARKING and out.vc.throttle == 0 and not out.done
    frame(t + 25.2, 5, t + 25.2, 226.1)
    out = frame(t + 25.5, 5, t + 25.5, 226.1)
    assert out.failure and len(calls) == 1 and task.elements_completed == {0, 1, 2, 3}
    assert probe.evidence["stationary_dynamic_evidence_complete"]
    assert not probe.evidence["junction_crossing_authorized"]
    assert probe.evidence["junction_stop_observation"]["first_green_blocked"]["object"]["id"] == 1
    assert (tmp_path / "signal25_diagnostics" / "observations.jsonl").is_file()
