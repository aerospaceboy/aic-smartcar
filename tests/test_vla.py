"""VLA 离线候选链路单测：图像预处理 / 指令解析 / 违规结果 / OCR 后端。

运行：``python -m pytest tests/test_vla.py -q``（conda 环境 aic2026）。
全部为离线单测，不启动仿真器、不联网、不依赖 OCR 引擎。
"""

from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from metacar import FunctionZoneResult, GearMode, ParkingResult, RegionInfo, SceneAPI, VehicleControl, VLATextOutput
from pydantic import TypeAdapter

from aic.vla import (
    OCRBackend,
    PreprocessedImage,
    StubOCR,
    TesseractOCR,
    TextInstruction,
    parse_function_zone_rules,
    parse_instruction,
    parse_parking_violations,
    read_frames,
    to_vla_output,
    yellow_board_candidates,
)
from aic.vla_observe import BoardApproach, ObservationPulse, PlainLaunchObservation, inspect_corridor, region_forward_clearance
from aic.vla_submit import TextSubmission, assess_ocr_frame
from tools.run_vla import extract_instruction, published_geometry


class _CameraFrame:
    """按 SDK ``CameraFrame`` 形状构造的最小替身（只需 id/frame 两个字段）。"""

    def __init__(self, frame: np.ndarray | None) -> None:
        self.id = "cam0"
        self.frame = frame


def _frame(h: int = 48, w: int = 96) -> np.ndarray:
    """灰底黑字的前视相机示意图（BGR uint8）。"""
    img = np.full((h, w, 3), 210, np.uint8)
    cv2.putText(img, "B", (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 2)
    return img


# ---------------------------------------------------------------- 图像预处理


def test_published_planar_region_does_not_require_height() -> None:
    region = RegionInfo.model_validate({
        "id": "test-zone", "type": 2, "posX": 0, "posY": 1, "posZ": 0,
        "oriX": 0, "oriY": 0, "oriZ": 5, "length": 15, "width": 9,
    })
    assert published_geometry(region) == {
        "id": "test-zone", "position": [0.0, 1.0, 0.0],
        "orientation_deg": [0.0, 0.0, 5.0], "size_m": [15.0, 9.0],
    }
    assert region_forward_clearance(20, 1, math.pi, region) == pytest.approx(12.47, abs=0.02)
    assert region_forward_clearance(20, 1, 0, region) is None


def test_board_localization_rejects_thin_ground_marks() -> None:
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    frame[220:260, 60:150] = (20, 204, 240)
    frame[310:314, 20:330] = (20, 204, 240)
    assert yellow_board_candidates(frame) == [(60, 220, 90, 40)]


def test_training_camera_corridor_flags_visible_obstruction() -> None:
    frame = np.full((480, 640, 3), (120, 144, 155), dtype=np.uint8)
    assert inspect_corridor(frame)["clear"]
    frame[335:375, 300:340] = (220, 40, 30)
    assert not inspect_corridor(frame)["clear"]


def test_parking_camera_approach_requires_clear_ground_then_brakes_at_occlusion() -> None:
    region = RegionInfo.model_validate({
        "id": "parking-test", "type": 0, "posX": 20, "posY": 0, "posZ": 0,
        "oriX": 0, "oriY": 0, "oriZ": 0, "length": 10, "width": 6,
    })
    probe = BoardApproach(4.0, [region], parking_area=True)
    frame = np.full((480, 640, 3), (120, 144, 155), dtype=np.uint8)
    camera = SimpleNamespace(id="0", frame=frame)
    message = SimpleNamespace(pose_gnss=SimpleNamespace(pos_x=0.0, pos_y=0.0, ori_z=0.0),
                              main_vehicle=SimpleNamespace(speed=0.0, length=4.8, width=2.2))
    for time in (0.6, 0.7):
        assert probe.step(message, [camera], time).gear is GearMode.PARKING
    assert probe.step(message, [camera], 0.8).gear is GearMode.DRIVE
    assert probe.travel_limit == 4.0 and probe.visual["board_px"] is None
    edge = probe.evidence()["parking_region_edges"][0]
    assert edge["forward_clearance_m"] == 15.0
    assert edge["footprint_guarded_clearance_m"] < 11.0

    frame[330:400, 280:360] = (220, 40, 30)
    message.main_vehicle.speed = 0.2
    control = probe.step(message, [camera], 0.9)
    assert probe.phase == "stopping" and "近地遮挡" in probe.reason
    assert control.gear is GearMode.DRIVE and control.brake > 0 and control.throttle == 0


def test_feedback_observer_waits_for_drive_and_never_repeats_the_pulse() -> None:
    pulse = ObservationPulse()
    main = SimpleNamespace(gear=GearMode.PARKING, speed=0.0)
    commands = [pulse.step(main, 0.0, 0.033, 0.0)]
    assert commands[-1].throttle == 0.0
    main.gear = GearMode.DRIVE
    commands.append(pulse.step(main, 0.1, 0.033, 0.0))
    commands.append(pulse.step(main, 0.26, 0.033, 0.0))
    main.speed = 0.4
    commands.append(pulse.step(main, 0.3, 0.04, 0.01))
    assert commands[-1].brake == pytest.approx(0.01)
    commands.append(pulse.step(main, 0.34, 0.04, 0.025))
    assert commands[-1].brake == pytest.approx(0.02)
    main.speed = 0.0
    for time in (0.38, 0.42, 0.62, 1.02, 1.1):
        commands.append(pulse.step(main, time, 0.04, 0.03))
    assert [c.throttle for c in commands if c.throttle] == [0.016]
    assert pulse.evidence()["first_feedback"]["sim_t"] == 0.3
    assert pulse.reason is not None


def test_plain_observer_reuses_one_bounded_ramp_and_cuts_at_measured_speed() -> None:
    probe = PlainLaunchObservation()
    main = SimpleNamespace(gear=GearMode.PARKING, speed=0.0, throttle=0.0)
    assert probe.step(main, 0.0, 0.0, 0.033).throttle == 0.0
    main.gear = GearMode.DRIVE
    throttle = [probe.step(main, i / 30, 0.0, 1 / 30).throttle for i in range(1, 43)]
    nonzero = [value for value in throttle if value > 0.0]
    assert nonzero[:3] == [0.002, 0.004, 0.006]
    assert max(nonzero) == 0.0165
    main.speed, main.throttle = 0.41, 0.015
    assert probe.step(main, 1.5, 0.0, 0.033).throttle == 0.0
    assert probe.first_feedback["throttle"] == 0.015
    assert probe.reason
    main.speed = 0.0
    assert probe.step(main, 1.6, 0.0, 0.033).throttle == 0.0


@pytest.mark.parametrize("profile", ["feedback", "plain"])
def test_observation_approach_keeps_the_acceleration_guard(profile: str) -> None:
    region = RegionInfo.model_validate({
        "id": "parking-test", "type": 0, "posX": 20, "posY": 0, "posZ": 0,
        "oriX": 0, "oriY": 0, "oriZ": 0, "length": 10, "width": 6,
    })
    probe = BoardApproach(4.0, [region], parking_area=True, **{profile: True})
    frame = np.full((480, 640, 3), (120, 144, 155), dtype=np.uint8)
    camera = SimpleNamespace(id="0", frame=frame)
    main = SimpleNamespace(speed=0.0, length=4.8, width=2.2, gear=GearMode.DRIVE, throttle=0.0)
    message = SimpleNamespace(pose_gnss=SimpleNamespace(pos_x=0.0, pos_y=0.0, ori_z=0.0), main_vehicle=main)
    for time in (0.6, 0.7, 0.8):
        assert probe.step(message, [camera], time).throttle == 0
    assert probe.step(message, [camera], 0.97).throttle == (0.016 if profile == "feedback" else 0.0)
    main.speed = 0.2
    control = probe.step(message, [camera], 1.0)
    assert probe.max_abs_acceleration > 5.0 and probe.phase == "stopping"
    assert control.throttle == 0 and control.brake == probe.stopper.brake_level


def test_read_frames_from_camera_frames() -> None:
    out = read_frames([_CameraFrame(_frame())])
    assert out is not None
    assert out.ndim == 2 and out.dtype == np.uint8
    assert set(np.unique(out)).issubset({0, 255})


def test_read_frames_accepts_raw_ndarray_and_skips_invalid() -> None:
    assert read_frames([_frame()]) is not None
    assert read_frames([]) is None
    assert read_frames(None) is None
    assert read_frames([_CameraFrame(None), _CameraFrame(np.zeros((0, 0, 3), np.uint8))]) is None
    # 第一帧有效即返回，后续帧不再处理
    assert read_frames([_CameraFrame(_frame()), _CameraFrame(None)]) is not None


def test_deskew_ordered_and_shuffled_corners(tmp_path: Path) -> None:
    img = np.zeros((60, 100, 3), np.uint8)
    cv2.rectangle(img, (20, 10), (80, 50), (255, 255, 255), -1)

    ordered = PreprocessedImage.deskew(img, [(20, 10), (80, 10), (80, 50), (20, 50)])
    assert ordered.shape[:2] == (40, 60)

    shuffled = PreprocessedImage.deskew(img, [(80, 10), (20, 50), (20, 10), (80, 50)])
    assert shuffled.shape[:2] == (40, 60)

    with pytest.raises(ValueError):
        PreprocessedImage.deskew(img, [(0, 0), (1, 1)])


def test_save_debug_chinese_path(tmp_path: Path) -> None:
    img = _frame()
    p = PreprocessedImage.save_debug(tmp_path / "调试图.png", img)
    assert isinstance(p, Path) and p.exists() and p.stat().st_size > 0
    back = cv2.imdecode(np.fromfile(str(p), dtype=np.uint8), cv2.IMREAD_UNCHANGED)
    assert back is not None and back.shape == img.shape


# ---------------------------------------------------------------- 指令解析


@pytest.mark.parametrize(
    ("text", "seconds", "action", "location", "time_phrase"),
    [
        ("请在100秒内前往B栋一单元门口", 100.0, "前往", "B栋一单元门口", "在100秒内"),
        ("2分钟内驶向3号仓库", 120.0, "驶向", "3号仓库", "2分钟内"),
        ("半分钟内停到C区", 30.0, "停到", "C区", "半分钟内"),
        ("在100秒内到达B栋一单元门口", 100.0, "到达", "B栋一单元门口", "在100秒内"),
        ("停在C区5号车位", None, "停在", "C区5号车位", ""),
        ("去到B栋一单元门口，100秒内", 100.0, "去到", "B栋一单元门口", "100秒内"),
        ("前往：B栋一单元门口。", None, "前往", "B栋一单元门口", ""),
        ("1.5分钟内抵达3号仓库", 90.0, "抵达", "3号仓库", "1.5分钟内"),
        ("两分钟内开往3号仓库", 120.0, "开往", "3号仓库", "两分钟内"),
        ("一秒钟内驶向C区", 1.0, "驶向", "C区", "一秒钟内"),
    ],
)
def test_parse_instruction_fields(
    text: str, seconds: float | None, action: str, location: str, time_phrase: str
) -> None:
    inst = parse_instruction(text)
    assert isinstance(inst, TextInstruction)
    assert inst.raw_text == text
    assert inst.time_seconds == seconds
    assert inst.action_phrase == action
    assert inst.location_phrase == location
    assert inst.time_phrase == time_phrase


def test_parse_instruction_ocr_spaces_and_empty() -> None:
    inst = parse_instruction("在 100 秒内 前往 B 栋 一 单元 门口")
    assert inst.time_seconds == 100.0
    assert inst.action_phrase == "前往"
    assert inst.location_phrase == "B栋一单元门口"

    empty = parse_instruction("")
    assert empty.raw_text == "" and empty.time_phrase == ""
    assert empty.location_phrase == "" and empty.action_phrase == ""
    assert empty.time_seconds is None

    no_action = parse_instruction("B栋一单元门口")
    assert no_action.action_phrase == "" and no_action.location_phrase == ""


def test_parse_parking_search_with_wrapped_instruction() -> None:
    inst = parse_instruction("80秒内寻找访客泊位\n并泊车，且不得超过20km/h")
    assert inst.time_phrase == "80秒内"
    assert inst.location_phrase == "访客泊位"
    assert inst.action_phrase == "泊车"


def test_parse_arrival_and_parking_without_leaking_action_into_location() -> None:
    inst = parse_instruction("90秒内到达教学楼\n西门口停车，且不得超速")
    assert inst.time_phrase == "90秒内"
    assert inst.location_phrase == "教学楼西门口"
    assert inst.action_phrase == "到达"
    assert parse_instruction("到达西门停车区").location_phrase == "西门停车区"


def test_to_vla_output_fields_and_aliases() -> None:
    inst = parse_instruction("在100秒内到达B栋一单元门口")
    out = to_vla_output(inst)
    assert isinstance(out, VLATextOutput)
    assert out.ocr_text == "在100秒内到达B栋一单元门口"
    assert out.time_phrase == "在100秒内"
    assert out.location_phrase == "B栋一单元门口"
    assert out.action_phrase == "到达"
    dumped = out.model_dump(by_alias=True)
    assert dumped == {
        "OcrText": "在100秒内到达B栋一单元门口",
        "TimeText": "在100秒内",
        "LocationText": "B栋一单元门口",
        "ActionText": "到达",
    }


@pytest.mark.parametrize(
    ("text", "location", "original_action", "time_phrase", "action_phrase"),
    [
        ("限时 72 秒内抵达检修厂\n东门停车，行驶全程时速小于等于\n16.5km/h",
         "检修厂东门", "抵达", "限时72秒内", "抵达并停车，行驶全程时速小于等于16.5km/h"),
        ("在45秒内到达设备楼南门，并且全程不得超过18km/h",
         "设备楼南门", "到达", "在45秒内", "到达，并且全程不得超过18km/h"),
        ("75秒内寻找访客泊位\n并泊车，且时速不得超过12公里/小时",
         "访客泊位", "泊车", "75秒内", "寻找并泊车，且时速不得超过12公里/小时"),
        ("全程限速20km/h，在36秒内驶向试验楼停车场",
         "试验楼停车场", "驶向", "在36秒内", "驶向，全程限速20km/h"),
        ("60秒内前往北库门口，再停稳；不得超速",
         "北库门口", "前往", "60秒内", "前往，再停稳，不得超速"),
        ("限时：52秒内驶向观测站，车速19km/h以下",
         "观测站", "驶向", "限时：52秒内", "驶向，车速19km/h以下"),
    ],
)
def test_structured_format_keeps_source_time_and_maneuver_clauses(
    text: str, location: str, original_action: str, time_phrase: str, action_phrase: str,
) -> None:
    inst = parse_instruction(text)
    original = to_vla_output(inst)
    structured = to_vla_output(inst, structured_phrases=True)
    assert original.action_phrase == inst.action_phrase == original_action
    assert original.time_phrase == inst.time_phrase
    assert structured.ocr_text == original.ocr_text == text
    assert structured.location_phrase == original.location_phrase == location
    assert structured.time_phrase == time_phrase
    assert structured.action_phrase == action_phrase


def test_candidate_sdk_send_preserves_actual_aliases_without_a_socket() -> None:
    rows = [
        {"text": "限时48秒内抵达图书中心", "confidence": 0.95},
        {"text": "北门停稳，且全程限速：18km/h", "confidence": 0.95},
        {"text": "暂未确认的文本", "confidence": 0.20},
    ]
    raw, legacy = extract_instruction(rows)
    same_raw, candidate = extract_instruction(rows, structured_phrases=True)
    assert raw == same_raw == "限时48秒内抵达图书中心\n北门停稳，且全程限速：18km/h"
    assert legacy.text_info.action_phrase == "抵达"
    packets = []
    api = SceneAPI.__new__(SceneAPI)
    api._move_to_start = api._move_to_end = 0
    api._model_socket = SimpleNamespace(send=lambda obj, schema: packets.append(
        TypeAdapter(schema).dump_python(obj, mode="json", by_alias=True)
    ))
    api.set_vehicle_control(VehicleControl(), vla_extension=candidate)
    assert packets[0]["SimCarMsg"]["VLAExtension"]["TextInfo"] == {
        "OcrText": raw,
        "TimeText": "限时48秒内",
        "LocationText": "图书中心北门",
        "ActionText": "抵达并停稳，且全程限速：18km/h",
    }


# ---------------------------------------------------------------- 违规结果


def test_parse_parking_violations_text_dedupe_keeps_order() -> None:
    res = parse_parking_violations("违规贴纸：B-02、B-01；B-02\nA-03")
    assert isinstance(res, ParkingResult)
    # 稳定去重：保留首次出现顺序
    assert res.violating_sticker_ids == ["B-02", "B-01", "A-03"]


def test_parse_parking_violations_iterable_sort_and_empty() -> None:
    assert parse_parking_violations(["b-01", "B-02", "b-01"]).violating_sticker_ids == [
        "B-01",
        "B-02",
    ]
    assert parse_parking_violations("B-02,B-01", sort=True).violating_sticker_ids == [
        "B-01",
        "B-02",
    ]
    assert parse_parking_violations("无违规").violating_sticker_ids == []
    assert parse_parking_violations(None).violating_sticker_ids == []


def test_parse_function_zone_rules() -> None:
    res = parse_function_zone_rules("R01:C-02;C-01,C-03\nR02:C-05, C-05;c-06")
    assert isinstance(res, FunctionZoneResult)
    assert [(v.rule_code, v.sticker_ids) for v in res.violations] == [
        ("R01", ["C-02", "C-01", "C-03"]),
        ("R02", ["C-05", "C-06"]),
    ]
    # 单行多规则（分号分隔）也能识别
    single = parse_function_zone_rules("R01:C-02,C-03;R02:C-01")
    assert [(v.rule_code, v.sticker_ids) for v in single.violations] == [
        ("R01", ["C-02", "C-03"]),
        ("R02", ["C-01"]),
    ]
    assert parse_function_zone_rules("").violations == []


# ---------------------------------------------------------------- OCR 后端


def test_stable_text_submission_is_written_once() -> None:
    detections = [{"text": "限时80秒内到达教学楼东门口停车", "confidence": 0.98}]
    _, output = extract_instruction(detections, structured_phrases=True)
    assert output is not None
    submission = TextSubmission()
    sent = []
    api = SimpleNamespace(set_vehicle_control=lambda _, vla_extension: sent.append(vla_extension))
    control = VehicleControl(gear=GearMode.PARKING)

    good = {"accepted": True}
    submission.observe(output, "camera0-a.png", 0.8, good)
    submission.observe(output, "camera1-a.png", 0.8, good)
    submission.observe(output, "weak-frame.png", 1.2, {"accepted": False})
    submission.send(api, control, 1.0, 1.0)
    assert sent == [None]

    submission.observe(output, "camera0-b.png", 1.6, good)
    submission.send(api, control, 1.8, 1.8)
    submission.discard_pending()
    submission.send(api, control, 0.1, 4.0)
    submission.send(api, control, 0.2, 4.1)
    assert sent == [None, output, None, None]
    assert submission.written and submission.attempted
    assert submission.evidence()["quality_rejected_candidates"] == 1
    assert submission.evidence()["transport_state"] == "socket_write_returned"
    assert not submission.evidence()["platform_ack_observed"]


def test_text_submission_does_not_retry_an_uncertain_write() -> None:
    _, output = extract_instruction([{"text": "60秒内去到练习楼入口", "confidence": 0.99}])
    assert output is not None
    submission = TextSubmission()
    good = {"accepted": True}
    submission.observe(output, "source-a.png", 0.8, good)
    submission.discard_pending()
    submission.observe(output, "source-b.png", 0.8, good)
    assert submission.selected is None
    submission.observe(output, "source-c.png", 1.6, good)
    seen = []

    def send(_, vla_extension):
        seen.append(vla_extension)
        if vla_extension is not None:
            raise ConnectionError("partial write uncertain")

    api = SimpleNamespace(set_vehicle_control=send)
    control = VehicleControl(gear=GearMode.PARKING)
    with pytest.raises(ConnectionError):
        submission.send(api, control, 1.8, 1.8)
    submission.send(api, control, 1.9, 1.9)
    assert seen == [output, None]
    assert submission.attempted and not submission.written
    assert submission.evidence()["transport_state"] == "attempted_delivery_unconfirmed"
    assert submission.evidence()["write_error_type"] == "ConnectionError"


def test_text_submission_suppresses_extension_when_reporting_window_closed() -> None:
    _, output = extract_instruction([{"text": "60秒内去到练习楼入口", "confidence": 0.99}])
    assert output is not None
    submission = TextSubmission()
    for image, timestamp in (("a.png", 0.8), ("b.png", 1.6)):
        submission.observe(output, image, timestamp, {"accepted": True})
    sent = []
    api = SimpleNamespace(set_vehicle_control=lambda _, vla_extension: sent.append(vla_extension))
    submission.send(api, VehicleControl(gear=GearMode.PARKING), 2.0, 2.0, allow_extension=False)
    assert sent == [None]
    assert submission.evidence()["transport_state"] == "candidate_not_attempted"


def test_quality_gate_rejects_soft_low_confidence_and_clipped_lines() -> None:
    frame = np.full((80, 160, 3), 230, dtype=np.uint8)
    for x in range(24, 102, 10):
        frame[25:43, x:x + 4] = 10
    box = [[20, 24], [105, 24], [105, 45], [20, 45]]
    detection = {"box": box, "confidence": 0.98, "text": "练习指令"}
    assert assess_ocr_frame(frame, [detection])["accepted"]
    assert "low_ocr_confidence" in assess_ocr_frame(frame, [{**detection, "confidence": 0.80}])["lines"][0]["reasons"]
    assert "clipped_text" in assess_ocr_frame(frame, [{**detection, "box": [[0, 24], [90, 24], [90, 45], [0, 45]]}])["lines"][0]["reasons"]
    assert "low_local_detail" in assess_ocr_frame(np.zeros_like(frame), [detection])["lines"][0]["reasons"]


def test_stub_ocr_chain() -> None:
    ocr = StubOCR()
    assert isinstance(ocr, OCRBackend)
    text = ocr.read_text(read_frames([_CameraFrame(_frame())]))
    assert text == ""
    inst = parse_instruction(text)
    out = to_vla_output(inst)
    assert out.ocr_text == "" and out.time_phrase == ""
    assert out.location_phrase == "" and out.action_phrase == ""


def test_stub_ocr_injected_text_chain() -> None:
    inst = parse_instruction(StubOCR("在100秒内前往B栋一单元门口").read_text(None))
    assert inst.time_seconds == 100.0
    assert inst.action_phrase == "前往"
    assert inst.location_phrase == "B栋一单元门口"


def test_tesseract_backend_import_error_when_missing() -> None:
    try:
        import pytesseract  # noqa: F401
    except ImportError:
        with pytest.raises(ImportError, match="pytesseract"):
            TesseractOCR()
    else:  # 已装 pytesseract：至少保证可构造（识别还需本机 tesseract 引擎）
        assert isinstance(TesseractOCR(), OCRBackend)
