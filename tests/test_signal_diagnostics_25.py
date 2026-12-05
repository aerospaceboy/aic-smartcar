import json
from types import SimpleNamespace

import numpy as np
from metacar import CameraFrame, CameraInfo, ObstacleInfo, ObstacleType, TrafficLightGroupInfo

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
