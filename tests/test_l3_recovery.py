from types import SimpleNamespace as Data

from metacar import GearMode, VehicleControl

from aic.continuous import ContinuousTask
from aic.controller import VehicleState
from aic.geometry import RoutePath
from aic.l3_recovery import L3GuardedRecovery
from aic.params import SceneParams
from aic.tasks import TaskOutput


def _fixture():
    names = ("车辆直行", "环岛驶入、驶出", "连续转弯", "十字路口通行", "匝道行驶", "车辆跟随", "车辆变道", "垂直车道泊车")
    elements = [Data(name=name, start_point=Data(x=i * 20, y=0), end_point=Data(x=(i + 1) * 20, y=0))
                for i, name in enumerate(names)]
    xy = [(i, 0) for i in range(161)]
    static = Data(roads=[], route=[Data(x=x, y=y) for x, y in xy], sub_scenes=elements)
    task = ContinuousTask(RoutePath(xy), elements[0].end_point, SceneParams(), static=static)
    task.observed_index = task.element_index = 2
    task.elements_completed = {0, 1}
    probe = L3GuardedRecovery()
    calls = []
    api = Data(skip_level=lambda: calls.append("skip"))
    car = Data(gear=GearMode.PARKING, speed=0.0, throttle=0.0, brake=1.0, length=4.814, width=2.18)

    def frame(now, index, clock, x, *, failure="", gear=GearMode.PARKING):
        car.gear = gear
        element = elements[index]
        status = Data(sub_scene_name=element.name, end_point=element.end_point, used_time=clock, time_limit=200.0)
        msg = Data(main_vehicle=car, scene_status=status, trajectory=[], traffic_light_groups=[], obstacles=[])
        state = VehicleState(x, 0, 0, 0, 0, 0, x, 0, 70, 100 + now)
        normal = TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=0.01), failure=failure)
        return probe.step(api, task, msg, state, normal, now=now, sdk_running=True)

    return probe, task, calls, frame


def test_l3_does_not_skip_before_the_prerequisite_failure_and_previous_checkpoints():
    probe, task, calls, frame = _fixture()
    frame(0.0, 2, 1.0, 41, failure="local failure without timeout")
    result = frame(0.2, 2, 1.2, 41, failure="local failure without timeout")
    assert result.failure and not calls and probe.evidence["state"] == "ineligible"


def test_l3_does_not_accept_a_new_element_before_the_request_frame_was_sent():
    probe, task, calls, frame = _fixture()
    task.element_records[2].timeout_observed = True
    frame(0.0, 2, 1.0, 41, failure="timeout")
    frame(0.2, 2, 1.2, 41, failure="timeout")
    assert calls == ["skip"]

    output = frame(0.3, 3, 0.0, 41)
    assert output.vc.gear is GearMode.PARKING
    assert probe.confirmed_at is None
    assert probe.evidence["skipped_elements"] == []

    probe.record_control_sent()
    frame(0.34, 3, 0.04, 41)
    assert probe.confirmed_at == 0.34


def test_l3_records_only_observed_skips_and_reenters_through_parked_handoffs(monkeypatch):
    probe, task, calls, frame = _fixture()
    task.element_records[2].timeout_observed = True
    frame(0.0, 2, 1.0, 41, failure="timeout")
    frame(0.2, 2, 1.2, 41, failure="timeout")
    assert calls == ["skip"]
    probe.record_control_sent()
    frame(0.3, 3, 0.0, 41)
    frame(0.65, 3, 0.35, 41)
    assert calls == ["skip"] and "起点" in probe.evidence["last_route_refusal"]
    frame(0.7, 3, 0.4, 60)
    assert calls == ["skip"] and "动态SDK轨迹" in probe.evidence["last_route_refusal"]

    def verified_geometry(_, __, state):
        return ((state.x, 0, 0), {"road": "verified", "lane": "verified"}), ""

    monkeypatch.setattr(probe, "_entry_geometry", verified_geometry)
    frame(0.8, 3, 0.5, 60)
    assert calls == ["skip", "skip"] and probe.evidence["intersection_local_refusal"]
    frame(0.9, 4, 0.0, 60)
    assert probe.second_ack is None
    probe.record_control_sent()
    frame(0.94, 4, 0.04, 60)
    out = frame(1.35, 4, 0.45, 80)
    assert out.vc.gear is GearMode.PARKING and probe.evidence["driving_resumed"]
    assert task.projection == 80 and task.elements_completed == {0, 1}
    task.observed_index = 4
    assert frame(1.5, 4, 0.6, 80).vc.throttle == 0.01

    task.observed_index = 6
    monkeypatch.setattr(probe, "_lane_context", lambda *args: {"crossed_route_borders": [("46", "97", "DASH_LINE")]})
    assert frame(1.7, 6, 0.0, 120).vc.gear is GearMode.PARKING and len(calls) == 2
    frame(2.01, 6, 0.31, 120)
    assert len(calls) == 3 and probe.evidence["lane_change_local_refusal"]
    task.observed_index = 7
    frame(2.11, 7, 0.0, 120)
    assert probe.lane_ack_at is None
    probe.record_control_sent()
    frame(2.15, 7, 0.04, 120)
    frame(2.55, 7, 0.44, 140)
    assert probe.final_resumed and task.projection == 140 and 7 in task.parking_tasks
    task.elements_completed.update({4, 5})
    task.parking_tasks[7].acceptance["stationary_search"] = {"park_confirmed": {"gear_feedback": "PARKING"},
                                                            "outcome": "audited sweep rejected"}
    frame(2.61, 7, 0.5, 140, failure="parking refusal")
    assert len(calls) == 3
    frame(2.91, 7, 0.8, 140, failure="parking refusal")
    assert len(calls) == 4
    probe.record_control_sent()
    probe.record_stream_end("platform_end")
    assert probe.evidence["state"] == "terminal_platform_end_observed" and probe.evidence["official_score"] is None
    assert [row["element_index"] for row in probe.evidence["skipped_elements"]] == [3, 4, 7]
    assert task.elements_completed == {0, 1, 4, 5}
