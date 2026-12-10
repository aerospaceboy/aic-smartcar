from types import SimpleNamespace as Data

from metacar import GearMode
from aic.controller import VehicleState
from aic.l4_roundabout_handoff import L4RoundaboutDrive
from aic.l4_settlement import L4Settlement, _SkipTransition
from aic.l5_settlement import L5Settlement
from aic.tasks import TaskOutput


def test_only_l3_uses_the_mapped_axle_roundabout_fit(monkeypatch):
    from types import SimpleNamespace
    from aic import l5_settlement

    calls = []

    def roundabout(task, *, fit_mapped_turns=False):
        calls.append(fit_mapped_turns)
        return SimpleNamespace(evidence={"planned_time_s": 106.})

    monkeypatch.setattr(l5_settlement, "prepare_roundabout_profile", roundabout)
    monkeypatch.setattr(l5_settlement, "prepare_road_profiles", lambda *args, **kwargs: {})
    task = SimpleNamespace(elements=[SimpleNamespace(name="环岛驶入、驶出")])
    for scene in ("lianxu", "lianxu2", "lianxu3"):
        candidate = l5_settlement.LowerLevelSettlement(scene)
        monkeypatch.setattr(candidate.entry, "bind", lambda task: None)
        candidate.prepare(task)
        assert task.later_road_profiles[0].evidence["planned_time_s"] == 106.
    assert calls == [False, False, True]


def test_l5_dispatch_uses_public_names_and_original_scene_for_relocation():
    candidate = L5Settlement()
    assert candidate.profile_drivers["环岛驶入、驶出"] is L4RoundaboutDrive
    assert "环形转弯" in candidate.profiled_roads
    assert "绿灯禁行" in candidate.junction_names
    assert candidate.road_tasks["上下坡驻车"] is L4Settlement.road_tasks["车辆紧急停止"]
    assert _SkipTransition(8, candidate.scene_key).scene == "lianxu5"
    assert _SkipTransition(8).scene == "lianxu4"


def test_l5_terminal_parking_receives_element_clock_and_preserves_sdk_completion():
    candidate = L5Settlement()
    seen = []
    def park_step(msg, state, dt):
        seen.append((state.sim_t, dt))
        return TaskOutput(Data(gear=GearMode.PARKING), done=True)
    candidate.parker = Data(step=park_step, state="hold", acceptance={"complete": True})
    candidate.park_times = 800., 805.
    goal = Data(x=1., y=0.)
    element = Data(name="垂直车道泊车", end_point=goal)
    task = Data(observed_index=0, elements=[element], static=object())
    api = Data(get_scene_static_data=lambda: task.static)
    status = Data(used_time=5.04, time_limit=200., end_point=goal, sub_scene_name=element.name)
    msg = Data(scene_status=status)
    state = VehicleState(0., 0., 0., 0., 0., 0., 0., 0., 0., 805.04)
    out = candidate.step(api, task, msg, state, None, now=600., sdk_running=True)
    assert abs(seen[0][0] - 5.04) < 1.e-8
    assert abs(seen[0][1] - .04) < 1.e-8
    assert not out.done


def test_shorter_road_binds_only_a_collinear_upstream_spawn_for_the_first_element():
    from aic.geometry import RoutePath
    from aic.l5_settlement import LowerLevelSettlement
    from aic.l4_settlement import _SkipTransition

    path = RoutePath([(0., 0.), (10., 0.), (30., 0.)])
    element = Data(start_point=Data(x=-5.6, y=0.), end_point=Data(x=30., y=0.))
    task = Data(elements=[element], sections=[Data(path=path)])
    for scene in LowerLevelSettlement.scenes:
        drive = LowerLevelSettlement(scene)
        drive.entry.bind(task)
        assert drive.entry._locate_route(task.sections, element) == (0, path, 0., 30.)
        assert _SkipTransition(0, scene).scene == scene
    element.start_point.y = 1.
    drive = LowerLevelSettlement("lianxu")
    drive.entry.bind(task)
    assert drive.entry._locate_route(task.sections, element) is None
