from types import SimpleNamespace as Data

import pytest
from metacar import GearMode, VehicleControl

from aic.continuous import ContinuousTask
from aic.controller import VehicleState
from aic.geometry import RoutePath
from aic.params import SceneParams
from aic.route_epoch_recovery import RECOVERY_PAIRS, ROUTE_EPOCH_MODES, RouteEpochRecovery
from aic.tasks import TaskOutput


def _point(x, y=0):
    return Data(x=x, y=y, z=0)


def _road(rid, left, right, *, successor=(), predecessor=(), has_stop=False):
    border = lambda offset, kind: Data(type=Data(name=kind), path_points=[_point(left, offset), _point(right, offset)])
    lane = Data(id=rid + "-1", width=4.0, path_points=[_point(left), _point(right)],
                left_border=border(2, "MIDDLE_LINE"), right_border=border(-2, "SIDE_LINE"))
    return Data(id=rid, lanes=[lane], driving_type=Data(name="MOTOR_VEHICLE_ALLOWED"),
                predecessor_ids=predecessor, successor_ids=successor,
                stop_line=[_point(right, -2), _point(right, 2)] if has_stop else [])


def _setup(mode, scene_key="lianxu4", capture_path=None):
    failed, target = RECOVERY_PAIRS[scene_key]
    elements = [Data(name="first", start_point=_point(0), end_point=_point(20)),
                Data(name="second", start_point=_point(20), end_point=_point(40)),
                Data(name=failed, start_point=_point(40), end_point=_point(99)),
                Data(name=target, start_point=_point(100), end_point=_point(250))]
    points = [_point(x) for x in range(251)]
    roads = [_road("in", 90, 170, successor=("out",), has_stop=True),
             _road("out", 200, 260, predecessor=("in",))]
    static = Data(roads=roads, route=points, sub_scenes=elements)
    task = ContinuousTask(RoutePath.from_route(points), elements[0].end_point, SceneParams(), static=static)
    task.observed_index = task.element_index = 2
    task.elements_completed = {0, 1}
    task.element_records[2].timeout_observed = True
    probe = RouteEpochRecovery(scene_key, mode)
    if capture_path is not None:
        probe.configure_capture(capture_path, {"roads": []}, lambda *_: None)
    calls = []
    api = Data(skip_level=lambda: calls.append("skip"), retry_level=lambda: calls.append("retry"),
               get_scene_static_data=lambda: static)

    def frame(now, raw, x=45, *, next_element=False, trajectory_x=45, sim=None,
              brake=1.0, gear=GearMode.PARKING, sdk_running=True, checkpoint=None):
        element = elements[3 if next_element else 2]
        status = Data(sub_scene_name=element.name, end_point=checkpoint or element.end_point,
                      used_time=raw, time_limit=200.0)
        car = Data(gear=gear, throttle=0.0, brake=brake, length=4.814, width=2.18)
        msg = Data(main_vehicle=car, scene_status=status, traffic_light_groups=[], obstacles=[],
                   trajectory=[_point(trajectory_x + i) for i in range(12)],
                   pose_gnss=Data(pos_x=x, pos_y=0), sensor=Data(ego_rgb_cams=[]))
        st = VehicleState(x, 0, 0, 0, 0, 0, x, 0, 30, 600 + (now if sim is None else sim))
        normal = TaskOutput(VehicleControl(gear=GearMode.DRIVE), failure="actual local refusal")
        return probe.step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)

    return probe, task, calls, frame


def _send_skip(probe, calls, frame):
    for t in (0, .06, .12, .18, .24):
        assert frame(t, 1.0 + t).vc.gear == GearMode.PARKING
    assert calls == ["skip"]
    probe.record_control_sent()


@pytest.mark.parametrize("mode", ROUTE_EPOCH_MODES)
def test_delayed_relocation_requires_new_trajectory_and_aborts_before_ring(mode):
    probe, task, calls, frame = _setup(mode)
    _send_skip(probe, calls, frame)
    assert not frame(.30, 0.0, next_element=True).failure
    assert not frame(.36, .06, 100.3, next_element=True).failure
    assert probe.evidence["confirmation_pose"]["xy_m"] == [45, 0]
    for t in (.42, .48, .54, .60, .66, .72):
        out = frame(t, t - .30, 100.3, next_element=True, trajectory_x=100)
        assert out.vc.gear == GearMode.PARKING and out.vc.throttle == 0
    assert out.failure and calls == ["skip"]
    assert probe.evidence["parked_route_epoch_verified"]
    assert probe.evidence["state"] == "roundabout_parked_epoch_verified"
    assert not probe.evidence["driving_resumed"] and task.elements_completed == {0, 1}


def test_persistent_wrong_pose_retries_once_and_rechecks_clock_and_new_route():
    probe, _, calls, frame = _setup(ROUTE_EPOCH_MODES[1])
    _send_skip(probe, calls, frame)
    for i in range(12):
        t = .30 + i * .10
        frame(t, t - .30, next_element=True)
    assert calls == ["skip", "retry"]
    probe.record_control_sent()
    assert not frame(1.48, .015, next_element=True).failure
    for t in (1.55, 1.62, 1.69, 1.76, 1.83, 1.90):
        out = frame(t, t - 1.48, 100.3, next_element=True, trajectory_x=100)
    assert out.failure and calls == ["skip", "retry"]
    assert probe.evidence["parked_route_epoch_verified"]
    assert probe.evidence["active_retry_count"] == 1
    assert probe.evidence["retry_frame_send_completed"]


def test_observe_only_expires_parked_without_retry_even_with_persistent_mismatch():
    probe, _, calls, frame = _setup(ROUTE_EPOCH_MODES[0])
    _send_skip(probe, calls, frame)
    for i in range(14):
        t = .30 + i * .10
        assert not frame(t, t - .30, next_element=True).failure
    out = frame(4.31, 4.01, next_element=True)
    assert out.failure and out.vc.gear == GearMode.PARKING and calls == ["skip"]
    assert probe.evidence["state"] == "route_epoch_unverified"


def test_retry_branch_does_not_claim_unchanged_target_clock():
    probe, _, calls, frame = _setup(ROUTE_EPOCH_MODES[1])
    _send_skip(probe, calls, frame)
    for i in range(12):
        t = .30 + i * .10
        frame(t, t - .30, next_element=True)
    assert calls == ["skip", "retry"]
    probe.record_control_sent()
    assert not frame(1.55, 1.25, 100.3, next_element=True, trajectory_x=100).failure
    assert not probe.evidence["parked_route_epoch_verified"]
    assert frame(5.43, 5.13, 100.3, next_element=True, trajectory_x=100).failure
    assert calls == ["skip", "retry"] and probe.evidence["state"] == "retry_route_epoch_unverified"


@pytest.mark.parametrize("mode", ROUTE_EPOCH_MODES)
def test_burst_frames_cannot_trigger_a_skip_and_wrong_checkpoint_is_unacknowledged(mode):
    probe, _, calls, frame = _setup(mode)
    for i in range(12):
        frame(i * .001, .50 + i * .05, sim=i * .05)
    assert not calls
    assert frame(4.1, 1.10, brake=0).failure
    assert probe.evidence["state"] == "park_epoch_unconfirmed"

    probe, _, calls, frame = _setup(mode)
    _send_skip(probe, calls, frame)
    assert not frame(.30, 0, next_element=True, checkpoint=_point(255)).failure
    assert probe.confirmed_at is None
    end = frame(3.26, 2.96, next_element=True, checkpoint=_point(255))
    assert end.failure and end.vc.gear == GearMode.PARKING and calls == ["skip"]


def test_next_junction_handoff_reuses_stationary_stop_line_protection(tmp_path, monkeypatch):
    monkeypatch.delenv("AIC_SIGNAL25_PHASE_CAPTURE", raising=False)
    probe, _, calls, frame = _setup(ROUTE_EPOCH_MODES[0], "lianxu5", tmp_path)
    _send_skip(probe, calls, frame)
    frame(.30, 0, next_element=True)
    for t in (.37, .44, .51, .58, .65, .72):
        out = frame(t, t - .30, 101.0, next_element=True, trajectory_x=100)
    assert not out.failure and out.vc.throttle == 0 and calls == ["skip"]
    assert probe.evidence["state"] == "junction_stop_line_survey"
    assert probe.evidence["junction_site"]["receiving_road_lane"] == ["out", "out-1"]
    assert probe.evidence["junction_crossing_authorized"] is False
    first_drive = frame(.80, .50, 101.0, next_element=True, trajectory_x=100)
    assert first_drive.vc.gear == GearMode.DRIVE and first_drive.vc.throttle == 0
