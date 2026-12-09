"""Ensure scoreboard attribution rejects conflicting or non-settled screenshots."""
import json

import numpy as np
import pytest

from tools import verify_training_score as scoring


def run(tmp_path):
    folder = tmp_path/"attempt"/"runs"/"000001_straight_r1"
    folder.mkdir(parents=True)
    data = {"scene":"straight","code_revision":"runtime","code_file_sha256":{"run_scene.py":"checksum"},
            "settlement":{"sdk_event":"platform_end","local_break":None}}
    (folder/"summary.json").write_text(json.dumps(data),encoding="utf8")
    for number in (1,2,3):
        (folder/f"original-window-{number}.png").write_bytes(str(number).encode())
    return folder


def fake_reader(image):
    return [([], "测试结束", .99), ([], "总分：110.00", .99)], None


def test_original_terminal_images_belong_to_the_pinned_continuous_scene(tmp_path, monkeypatch):
    folder = run(tmp_path)
    attempt = folder.parent.parent
    summary_path = folder / "summary.json"
    summary = json.loads(summary_path.read_bytes())
    summary["scene"] = "lianxu5"
    summary_path.write_text(json.dumps(summary))
    config = attempt / "config.json"
    config.write_text(json.dumps({"scene": "lianxu5", "candidate": "runtime"}))
    (attempt / "client.json").write_text(json.dumps({"pid": 123}))
    request = folder / "terminal_recovery_request.json"
    request.write_text(json.dumps({"terminal_skip_frame_send_completed": True}))
    views = []
    for index, age in enumerate((4., 10., 18.), start=1):
        target = folder / f"terminal-wait-window-{index}.png"
        (folder / f"original-window-{index}.png").rename(target)
        views.append(dict(file=target.name, client_pid=123, after_request_s=age,
                          utc_epoch_s=request.stat().st_mtime + age))
    execution = dict(stop_reason="terminal_ack_watchdog", terminal_wait_views=views)
    (attempt / "execution.json").write_text(json.dumps(execution))
    monkeypatch.setattr(scoring, "version", lambda name: "test")
    monkeypatch.setattr(scoring, "score_window", lambda path: np.zeros((40,90,3), dtype=np.uint8))
    monkeypatch.setattr(scoring, "windows_read", lambda paths: {p.name: "测试结束 总分:110.00" for p in paths})
    assert scoring.verify(folder, 110, fake_reader)["joint_frames"] == 3
    (attempt / "client.json").write_text(json.dumps({"pid": 124}))
    assert scoring.verify(folder, 110, fake_reader)["score"] is None
    config.write_text(json.dumps({"scene": "lianxu5", "candidate": "different"}))
    assert scoring.verify(folder, 110, fake_reader)["status"] == "not_naturally_settled"


def test_verified_score_requires_two_independent_frames_and_normalizes_punctuation(tmp_path, monkeypatch):
    folder = run(tmp_path)
    monkeypatch.setattr(scoring,"version",lambda name:"test")
    monkeypatch.setattr(scoring,"score_window",lambda p:np.zeros((40,90,3),dtype=np.uint8))
    monkeypatch.setattr(scoring,"windows_read",lambda files:{p.name:"测 试 结 束 ， 总 、 ： 110 ． 00" for p in files})
    evidence=scoring.verify(folder,110,fake_reader)
    assert evidence["score"]==110
    assert evidence["joint_frames"]==3
    assert evidence["source"]=="machine_verified_original_ui"


def test_native_numeric_region_can_recognize_decimal_as_centered_dot(tmp_path, monkeypatch):
    folder = run(tmp_path)
    monkeypatch.setattr(scoring, "version", lambda name: "test")
    monkeypatch.setattr(scoring, "score_window",
                        lambda path, **kwargs: np.zeros((40, 90, 3), dtype=np.uint8))
    monkeypatch.setattr(scoring, "windows_read", lambda files: {
        path.name: "110 · 00" if path.name.startswith("digits-") else "测试结束 总分 110《00"
        for path in files
    })
    evidence = scoring.verify(folder, 110, fake_reader)
    assert evidence["joint_frames"] == 3
    assert evidence["score"] == 110
    assert {row["windows_ocr_match"] for row in evidence["windows"]} == {"fixed_numeric_region"}


def test_disagreement_in_third_png_keeps_score_pending(tmp_path, monkeypatch):
    folder = run(tmp_path)
    monkeypatch.setattr(scoring,"version",lambda name:"test")
    monkeypatch.setattr(scoring,"score_window",lambda p:np.zeros((40,90,3),dtype=np.uint8))
    monkeypatch.setattr(scoring,"windows_read",lambda files:{
        p.name:"测试结束 总分:100.00" if "3.png" in p.name else "测试结束 总分:110.00" for p in files})
    assert scoring.verify(folder,110,fake_reader)["status"]=="ui_recognition_pending"


def test_ignored_scores_after_local_break(tmp_path):
    folder = run(tmp_path)
    path=folder/"summary.json"
    data=json.loads(path.read_bytes())
    data["settlement"]["local_break"]="session_timeout"
    path.write_text(json.dumps(data),encoding="utf8")
    assert scoring.verify(folder,110,fake_reader)["status"]=="not_naturally_settled"

def test_scoped_external_safety_stop_cannot_be_counted(tmp_path):
    folder = run(tmp_path)
    stop = folder.parent.parent/"safety-stop.json"
    stop.write_text(json.dumps({"reason": "candidate_uphill_rollback", "client_pid": 17}), encoding="utf8")
    receipt = scoring.verify(folder, 110, fake_reader)
    assert receipt["status"] == "safety_stopped"
    assert receipt["score"] is None
    assert receipt["safety_stop"]["client_pid"] == 17

def test_rapid_can_use_fixed_decimal_region_after_label_split(tmp_path, monkeypatch):
    folder = run(tmp_path)
    monkeypatch.setattr(scoring, "version", lambda name: "test")
    monkeypatch.setattr(scoring, "score_window",
                        lambda path, numeric=False: np.zeros((40 if numeric else 60, 90, 3), dtype=np.uint8))
    monkeypatch.setattr(scoring, "windows_read", lambda files: {path.name: "测试结束 总分:110.00" for path in files})

    def split_reader(image):
        if image.shape[0] == 40:
            return [([], "110.00", .99)], None
        return [([], "测试结束", .99), ([], "总分:1", .99), ([], "110.00", .99)], None

    evidence = scoring.verify(folder, 110, split_reader)
    assert evidence["joint_frames"] == 3
    assert evidence["score"] == 110
    assert all(row["rapidocr_numeric_lines"] == [("110.00", .99)] for row in evidence["windows"])


def test_native_numeric_region_does_not_join_separate_integer_tokens(tmp_path, monkeypatch):
    folder = run(tmp_path)
    monkeypatch.setattr(scoring, "version", lambda name: "test")
    monkeypatch.setattr(scoring, "score_window",
                        lambda path, **kwargs: np.zeros((40, 90, 3), dtype=np.uint8))

    def read_crops(paths):
        return {
            path.name: (
                "1 110 ． 00" if path.name.endswith("2.png") else "110 · 00"
            ) if path.name.startswith("digits-") else "测试结束 总允、：110．00"
            for path in paths
        }

    monkeypatch.setattr(scoring, "windows_read", read_crops)
    evidence = scoring.verify(folder, 110, fake_reader)
    assert evidence["joint_frames"] == 2
    assert evidence["score"] == 110
    assert evidence["windows"][1]["windows_ocr_numeric_text"] == "1 110 ． 00"
    assert evidence["windows"][1]["windows_ocr_score"] is None


@pytest.mark.parametrize(("alternate", "expected_status"), [
    ("170 · 00", "verified"),
    ("100 · 00", "ui_recognition_pending"),
])
def test_only_out_of_range_crop_read_is_rejected(tmp_path, monkeypatch, alternate, expected_status):
    folder = run(tmp_path)
    monkeypatch.setattr(scoring, "version", lambda name: "test")
    monkeypatch.setattr(scoring, "score_window",
                        lambda path, **kwargs: np.zeros((40, 90, 3), dtype=np.uint8))
    monkeypatch.setattr(scoring, "windows_read", lambda paths: {
        path.name: alternate if path.name.startswith("digits-") else (
            "测试结束 总允、：110．00" if path.name.endswith("2.png") else "测试结束 总分：110．00"
        )
        for path in paths
    })
    evidence = scoring.verify(folder, 110, fake_reader)
    assert evidence["joint_frames"] == 2
    assert evidence["status"] == expected_status
    if expected_status == "verified":
        assert evidence["windows"][1]["windows_ocr_rejected_numeric_score"] == "170.00"
