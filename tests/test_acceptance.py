from types import SimpleNamespace as Obj

from aic.acceptance import RoadObservations
from aic.report import telemetry_status


def test_full_footprint_detects_a_boundary_outside_the_vehicle_center():
    boundary = Obj(type=Obj(name="SIDE_LINE"),
                   path_points=[Obj(x=-3.0, y=0.95), Obj(x=3.0, y=0.95)])
    lane = Obj(left_border=boundary, right_border=boundary)
    static = Obj(roads=[Obj(lanes=[lane])])
    observer = RoadObservations(static, "chunzhichedaoboche")
    car = Obj(main_vehicle=Obj(length=4.8, width=2.18))
    assert observer.observe(car, Obj(x=0.0, y=0.0, yaw=0.0)) == ("SIDE_LINE",)
    assert observer.evidence()["full_footprint_line_overlap_frames"] == {"SIDE_LINE": 1}


def test_line_overlap_is_reported_beside_task_completion():
    evidence = {"complete": True, "requires_scenario_evidence": True,
                "full_footprint_lane_geometry_available": True,
                "full_footprint_line_overlap_frames": {"SOLID_LINE": 1}}
    assert telemetry_status({"acceptance": evidence}) == "REAL_COMPLETE_WITH_LINE_OVERLAP"
    evidence["full_footprint_line_overlap_frames"] = {}
    assert telemetry_status({"acceptance": evidence}) == "REAL_COMPLETE"
