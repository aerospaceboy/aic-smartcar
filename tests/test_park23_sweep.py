import json
import math
from pathlib import Path

from aic.park23_space import Space, plan
from aic.parking_plan import Slot, VehicleFootprint


def test_complete_sweep_from_recorded_initial_pose_with_all_slot_neighbors():
    root=Path(__file__).resolve().parents[1]
    folder=next((root/"logs/parking_slot_probe").glob("*171030*yixingchedaoboche"))
    frame=json.loads((folder/"frames.jsonl").open(encoding="utf8").readline())
    geometry=json.loads((folder/"geometry.json").read_text(encoding="utf8"))
    def box(o):
        return (*o["position_xyz"][:2],-math.radians(o["orientation_deg"][2]),*o["length_width_height_m"][:2])
    start=(*frame["pose_xyz"][:2],-math.radians(frame["yaw_sdk_deg"]))
    slot=Slot(*box(frame["slots"][0]))
    environment=Space(geometry,slot,start,VehicleFootprint(*frame["ego_size_m"][:2]),[box(o) for o in frame["neighbor_vehicles"]])
    legs,design=plan(environment,start)
    assert [leg.gear for leg in legs]==[1,-1]
    assert min(p[0] for p in design["certificates"])>=.15
    assert min(p[1] for p in design["certificates"])>=.18
    assert design["terminal_slot_m"]>.025
    # The previously imposed 20 cm center circle excludes this valid pose.
    assert math.dist(design["target"][:2],(slot.x,slot.y))>.2


def test_stationary_drive_wheel_speed_does_not_trigger_braking(tmp_path):
    from types import SimpleNamespace

    from aic.park23_trial import SweptParking23

    trial = SweptParking23(None, None, tmp_path)
    pedals = SimpleNamespace(throttle=.006)
    def frame(t, y, speed, acceleration):
        return SimpleNamespace(sim_t=t, x=-6.35, y=y, yaw=-math.pi / 2,
                               v=speed, a=acceleration)

    # Consecutive real samples in run 160151 alternated wheel speed at one GNSS pose.
    for i, speed in enumerate((-.014, .017, -.021, .021, -.021, .019)):
        throttle, brake = trial.launch(frame(.36 + i / 30, 30., speed, 1.25), pedals, 1 / 30)
        assert trial.breakaway is None
        assert throttle > 0. and brake == 0.

    # In 155554 the next two GNSS steps confirm forward travel over three frames.
    trial.launch(frame(1.673, 30., .008, .21), pedals, 1 / 30)
    trial.launch(frame(1.706, 29.999, .026, .54), pedals, 1 / 30)
    throttle, brake = trial.launch(frame(1.740, 29.997, .081, 1.65), pedals, 1 / 30)
    assert trial.breakaway == 1.740
    assert throttle == 0. and brake > 0.
