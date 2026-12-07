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
