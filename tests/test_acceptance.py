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


def test_pedestrian_observation_records_sample_and_footprint_events_without_certifying_yield():
    observer = RoadObservations(Obj(roads=[]), "youxingrenyouzhuan")
    st = Obj(x=0.0, y=0.0, yaw=0.0, sim_t=1.0, v=1.0)
    pedestrian = Obj(id=7, type=Obj(name="PEDESTRIAN"), pos_x=4.0, pos_y=0.0, length=0.5, width=0.6, ori_z=0.0)
    msg = Obj(main_vehicle=Obj(length=4.8, width=2.18), obstacles=[pedestrian])
    observer.observe(msg, st)
    nearby = observer.evidence()["nearby_traffic_observations"]
    assert nearby["closest_by_type"]["PEDESTRIAN"]["footprint_clearance_m"] == 1.35
    pedestrian.pos_x = 2.0
    st.sim_t = 1.1
    observer.observe(msg, st)
    evidence = observer.evidence()
    nearby = evidence["nearby_traffic_observations"]
    assert nearby["observed_samples_by_type"] == {"PEDESTRIAN": 2}
    assert nearby["footprint_overlap_frames_by_type"] == {"PEDESTRIAN": 1}
    assert nearby["first_overlap_by_type"]["PEDESTRIAN"]["sim_t"] == 1.1
    assert not evidence["traffic_rules_verified"]


def test_signal_observations_associate_directed_lane_and_measure_from_bumper():
    def points(*pairs):
        return [Obj(x=x, y=y) for x, y in pairs]

    def road(road_id, lane_points, stop):
        lane = Obj(width=3.75, path_points=lane_points)
        lane.left_border = lane.right_border = Obj(type=Obj(name="DASH_LINE"), path_points=[])
        return Obj(id=road_id, lanes=[lane], stop_line=stop)

    ahead = road("east", points((-10, 0), (10, 0)), points((10, -3), (10, 3)))
    side = road("north", points((6, -10), (6, 10)), points((3, 0), (9, 0)))
    observer = RoadObservations(Obj(roads=[side, ahead], route=points((-10, 0), (30, 0))), "lvdengjinxing")
    phase = Obj(name="RED")
    lights = [Obj(id="cross", road_id="north", straight_state=Obj(name="RED")),
              Obj(id="main", road_id="east", straight_state=phase)]
    msg = Obj(main_vehicle=Obj(length=4.8, width=2.18), traffic_light_groups=[Obj(traffic_lights=lights)])
    for i in range(7):
        observer.observe(msg, Obj(x=6.0, y=0.0, yaw=0.0, sim_t=i / 10.0, v=0.0))
    phase.name = "GREEN"
    observer.observe(msg, Obj(x=7.4, y=0.0, yaw=0.0, sim_t=0.7, v=1.0))
    observer.observe(msg, Obj(x=7.8, y=0.0, yaw=0.0, sim_t=0.8, v=1.0))
    evidence = observer.evidence()
    observed = evidence["straight_signal_approach_observations"]
    assert observed["matched_phase_frames"] == {"RED": 7, "GREEN": 2}
    assert observed["first_red_stationary_0_to_3m_observation"]["front_to_line_m"] == 1.6
    assert observed["first_red_stationary_0_to_3m_observation"]["light_id"] == "main"
    assert observed["front_crossings_by_unchanged_phase"] == {"GREEN": 1}
    assert not evidence["exit_blockage_associated"]
    assert not evidence["traffic_rules_verified"]
