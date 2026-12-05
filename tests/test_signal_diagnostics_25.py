import json
from types import SimpleNamespace

import cv2
import numpy as np
from metacar import CameraFrame, CameraInfo, GearMode, ObstacleInfo, ObstacleType, TrafficLightGroupInfo

from aic.signal_diagnostics_25 import Signal25Diagnostics


def test_samples_sdk_light_sources_and_stopped_camera_without_changing_state(tmp_path):
    coordinates = {"x": 0, "y": 0, "z": 0}
    camera = CameraInfo.model_validate({"Id": "ego-front", "Position": coordinates,
                                        "Angle": {"orix": 0, "oriy": 0, "oriz": 0},
                                        "Fov": 60, "IntrinsicMatrix": [], "ImageW": 80, "ImageH": 80})
    signal = {"id": "light-a", "roadId": "crossroad", "Position": coordinates,
              "turnLeftState": 1, "turnLeftRemainder": 0.0, "turnRightState": 1, "turnRightRemainder": 0.0,
              "straightState": 2, "straightRemainder": 4.0}
    obstacle = {"id": -1, "type": ObstacleType.STATIC, "posX": 9.0, "posY": 0.0, "posZ": 0.0,
                "velX": 0.0, "velY": 0.0, "velZ": 0.0, "oriX": 0.0, "oriY": 0.0, "oriZ": 0.0,
                "length": 1.2, "width": 0.5, "height": 0.4, "RedundantValue": None}
    msg = SimpleNamespace(traffic_light_groups=[], sensor=SimpleNamespace(ego_rgb_cams=[camera]),
                          obstacles=[ObstacleInfo.model_validate(obstacle)])
    st = SimpleNamespace(sim_t=0.0, x=0.0, y=0.0, yaw=0.0, v=0.0, s=15.5)
    frame = CameraFrame(camera.id, np.zeros((80, 80, 3), dtype=np.uint8))

    diag = Signal25Diagnostics(tmp_path, {}, lambda path, image: path.write_bytes(b"test image"))
    diag.observe(msg, st, [frame], ("ego-road", 1.5))
    st.sim_t = 0.1
    diag.observe(msg, st, [frame], ("ego-road", 1.5))
    st.sim_t = 0.2
    msg.traffic_light_groups = [TrafficLightGroupInfo.model_validate({"id": "group-id", "trafficLightState": [signal]})]
    diag.observe(msg, st, [frame], ("ego-road", 1.5))
    st.sim_t = 0.3
    diag.observe(msg, st, [frame], ("crossroad", None))
    st.sim_t = 3.1
    diag.observe(msg, st, [frame], ("crossroad", 1.5))

    observations = [json.loads(line) for line in diag.timeline.read_text(encoding="utf-8").splitlines()]
    assert [row["light_match_status"] for row in observations] == [
        "no_light_groups", "lights_on_other_roads", "approach_light_outside_geometric_match", "matched_GREEN"]
    assert observations[1]["traffic_light_groups"][0]["traffic_lights"][0]["road_id"] == "crossroad"
    assert observations[0]["obstacles_within_55m"][0]["id"] == -1
    assert observations[0]["obstacles_within_55m"][0]["type_name"] == "STATIC"
    assert observations[0]["images"][0]["camera_id"] == "ego-front"
    assert (tmp_path / observations[0]["images"][0]["file"]).exists()
    assert diag.evidence["stationary_ego_images"] == 2
    assert diag.evidence["phase_publication_frames"]["stop_window_no_light_groups"] == 2


def test_phase_capture_pairs_full_decoded_images_and_all_sdk_inputs(tmp_path, monkeypatch):
    monkeypatch.setenv("AIC_SIGNAL25_PHASE_CAPTURE", "1")
    point = {"x": 0, "y": 0, "z": 0}
    camera = CameraInfo.model_validate({"Id": "front", "Position": point, "Angle": {"orix": 0, "oriy": 0, "oriz": 0},
                                        "Fov": 60, "IntrinsicMatrix": [], "ImageW": 8, "ImageH": 7})
    speed = {"vel_x": 2.5, "vel_y": -0.3}
    moving = SimpleNamespace(id=1, type=ObstacleType.CAR, pos_x=1.0, pos_y=0.0, pos_z=0.0, vel_z=0.0,
                             ori_x=0.0, ori_y=0.0, ori_z=0.0, length=4.0, width=2.0, height=1.5,
                             extension="do not archive", **speed)
    sensor = SimpleNamespace(ego_rgb_cams=[camera])
    pose = SimpleNamespace(pos_x=2.0, pos_y=0.0, pos_z=0.25, ori_x=0.0, ori_y=0.0, ori_z=1.0,
                           vel_x=0.0, vel_y=0.0, vel_z=0.0)
    body = SimpleNamespace(length=4.814, width=2.18, height=1.55, speed=0.0, gear=GearMode.PARKING)
    msg = SimpleNamespace(sensor=sensor, obstacles=[moving], pose_gnss=pose, main_vehicle=body)
    diag = Signal25Diagnostics(tmp_path, {}, lambda *_: None)
    state = SimpleNamespace(sim_t=0.0, x=2.0, y=0.0, yaw=1.0, v=0.0, s=16.0)
    image = np.arange(8 * 7 * 3, dtype=np.uint8).reshape(7, 8, 3)
    for idx in range(10):
        lights = [{"id": str(i), "roadId": str(i), "Position": point,
                   "straightState": 1 if idx < 4 else 2, "straightRemainder": 4.0,
                   "turnLeftState": 1, "turnLeftRemainder": 0.0, "turnRightState": 1, "turnRightRemainder": 0.0}
                  for i in range(4)]
        msg.traffic_light_groups = [TrafficLightGroupInfo.model_validate({"id": "g", "trafficLightState": lights})]
        state.sim_t = idx / 30
        pixels = np.zeros((2, 2, 3), dtype=np.uint8) if idx == 6 else image + idx
        diag.observe(msg, state, [CameraFrame(camera.id, pixels)], ("0", 1.5))
    capture = diag.phase_capture
    records = [json.loads(row) for row in capture.timeline.read_text(encoding="utf-8").splitlines()]
    photos = [json.loads(row) for row in capture.index.read_text(encoding="utf-8").splitlines()]
    assert len(records) == 10 and records[4]["frame_id"] == 4
    assert records[4]["pose_gnss"]["pos_z"] == 0.25
    assert len(records[4]["traffic_light_groups"][0]["traffic_lights"]) == 4
    assert {k: records[4]["obstacles"][0][k] for k in speed} == speed
    assert "extension" not in records[4]["obstacles"][0]
    assert records[6]["received_camera_shapes"][0]["matches_published_resolution"] is False
    assert [photo["frame_id"] for photo in photos] == [1, 2, 3, 4, 5, 7, 8, 9]
    for photo in photos:
        encoded = (capture.directory / photo["file"]).read_bytes()
        restored = cv2.imdecode(np.frombuffer(encoded, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
        assert np.array_equal(restored, image + photo["frame_id"])
    assert diag.evidence["phase_capture"]["original_encoded_bytes_available"] is False


def test_diagnostic_records_first_capture_error_and_stops_sampling(tmp_path, monkeypatch):
    monkeypatch.setenv("AIC_SIGNAL25_PHASE_CAPTURE", "1")
    diag = Signal25Diagnostics(tmp_path, {}, lambda *_: None)
    msg = SimpleNamespace(traffic_light_groups=[], sensor=SimpleNamespace(ego_rgb_cams=[]))
    state = SimpleNamespace(sim_t=1.0, x=2.0, y=0.0, yaw=1.0, v=0.0, s=16.0)
    diag.observe(msg, state, [], ("0", 1.5))
    first = diag.evidence["first_error"]
    assert first.startswith("AttributeError:") and "pose_gnss" in first
    diag.observe(None, state, [], ("0", 1.5))
    assert diag.evidence["first_error"] == first


def test_approach_views_take_one_native_sample_per_band(tmp_path, monkeypatch):
    monkeypatch.setenv("AIC_SIGNAL25_PHASE_CAPTURE", "1")
    monkeypatch.setenv("AIC_SIGNAL25_APPROACH_VIEWS", "1")
    camera = CameraInfo.model_validate({
        "Id": "front", "Position": {"x": 0, "y": 0, "z": 0}, "Angle": {"orix": 0, "oriy": 0, "oriz": 0},
        "Fov": 60, "IntrinsicMatrix": [], "ImageW": 8, "ImageH": 7,
    })
    pose = SimpleNamespace(pos_x=0, pos_y=0, pos_z=0, vel_x=0, vel_y=0, vel_z=0, ori_x=0, ori_y=0, ori_z=0)
    vehicle = SimpleNamespace(length=4.8, width=2.18, height=1.55, speed=1.0, gear=GearMode.DRIVE)
    msg = SimpleNamespace(traffic_light_groups=[], sensor=SimpleNamespace(ego_rgb_cams=[camera]),
                          obstacles=[], pose_gnss=pose, main_vehicle=vehicle)
    diag = Signal25Diagnostics(tmp_path, {}, lambda *_: None)
    st = SimpleNamespace(sim_t=0, x=0, y=0, yaw=0, v=1.0, s=0)
    pixels = np.zeros((7, 8, 3), dtype=np.uint8)
    frame = CameraFrame(camera.id, pixels)
    for i, distance in enumerate((11, 10.9, 10.8, 6, 2.8, 2.7, -.1)):
        st.sim_t = i / 30
        diag.observe(msg, st, [] if i == 0 else [frame], ("ego-road", distance))
    evidence = diag.evidence["phase_capture"]
    assert [x["frame_id"] for x in evidence["approach_views"]] == [1, 3, 4]
    assert evidence["images"] == 3 and evidence["authorizes_release"] is False
