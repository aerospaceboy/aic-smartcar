"""Attribute an archived platform training score to its run using local evidence."""
import argparse
import hashlib
from importlib.metadata import version
import json
import math
from pathlib import Path
import re

import subprocess
import unicodedata
from tempfile import TemporaryDirectory

import cv2
import numpy as np

TOTAL = re.compile(r"总分[:：]([0-9]{1,4}\.[0-9]{2})(?![0-9.])")
WINDOWS_TOTAL = re.compile(r"测试结束[,、]?总[分、]:([0-9]{1,4}\.[0-9]{2})\Z")
DIGITS = re.compile(r"([0-9]{1,4}\.[0-9]{2})\Z")
WINDOWS_DIGITS = re.compile(r"([0-9]{1,4})\s*[.·]\s*([0-9]{2})\Z")
CONTRAST_SEGMENTED_DIGITS = re.compile(r"([0-9](?:\s+[0-9]){1,3})\s*[.·]\s*([0-9]{2})\Z")
LOG_TOTAL = re.compile(r"总分:\s*([0-9]+(?:\.[0-9]+)?)")


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def compact(value):
    return re.sub(r"\s+", "", unicodedata.normalize("NFKC", value))


def score_window(path, *, numeric=False):
    im = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
    if im is None or min(im.shape[:2]) < 300:
        raise ValueError("Missing full-size SmartCar settlement window")
    height, width = im.shape[:2]
    if numeric:
        area = im[round(height*.519):round(height*.564),round(width*.492):round(width*.570)]
        gray = cv2.cvtColor(area,cv2.COLOR_BGR2GRAY)
        enlarged = cv2.resize(gray,None,fx=2,fy=2,interpolation=cv2.INTER_CUBIC)
        return cv2.copyMakeBorder(enlarged,24,24,40,40,cv2.BORDER_CONSTANT,value=0)
    return im[round(height*.415):round(height*.585), round(width*.375):round(width*.625)]


def rapid_engine():
    from rapidocr_onnxruntime import RapidOCR
    return RapidOCR(intra_op_num_threads=2, inter_op_num_threads=1)


def windows_read(crops):
    script = Path(__file__).with_name("read_settlement_windows_ocr.ps1").resolve()
    # Supply paths as literals to Windows PowerShell, which exposes the WinRT OCR runtime.
    def literal(path):
        return "'" + str(path).replace("'", "''") + "'"
    command = "& " + literal(script) + " -Images @(" + ",".join(map(literal, crops)) + ")"
    result = subprocess.run(["powershell.exe", "-NoProfile", "-NonInteractive", "-Command", command],
                            check=True, capture_output=True, timeout=35, encoding="utf8")
    return {row["file"]:row["text"] for row in json.loads(result.stdout)}


def native_score(text):
    clean = compact(text)
    matches = TOTAL.findall(clean)
    if len(matches) == 1:
        return matches[0], "label"
    match = WINDOWS_TOTAL.fullmatch(clean)
    if not matches and match:
        return match.group(1), "label_variant"
    return None, None


def native_digits(text, *, contrast=False):
    if not text:
        return None
    text = unicodedata.normalize("NFKC", text).strip()
    match = WINDOWS_DIGITS.fullmatch(text)
    if match:
        return match.groups()
    if contrast:
        # The label is outside the bright numeric crop. Windows OCR can
        # still segment each lit digit into a separate token.
        match = CONTRAST_SEGMENTED_DIGITS.fullmatch(text)
        if match:
            return compact(match.group(1)), match.group(2)
    return None


def verify(folder, ceiling, engine=None):
    summary = read(folder/"summary.json")
    finish = summary.get("settlement") or {}
    execution_file = folder.parent.parent/"execution.json"
    execution = read(execution_file) if execution_file.is_file() else {}
    fingerprints = summary.get("code_file_sha256") or {}
    receipt = {
        "run":folder.name, "scene":summary["scene"], "revision":summary.get("code_revision"),
        "source_file_count":len(fingerprints),
        "source_set_sha256":hashlib.sha256(json.dumps(fingerprints,sort_keys=True).encode()).hexdigest(),
        "summary_sha256":sha(folder/"summary.json"), "sdk_event":finish.get("sdk_event"),
        "local_break":finish.get("local_break"), "operator_stop":execution.get("stop_reason"),
        "ceiling":ceiling, "score":None, "source":None, "verifier_sha256":sha(Path(__file__)),
    }
    safety_stop = execution_file.with_name("safety-stop.json")
    if safety_stop.is_file():
        return dict(receipt, status="safety_stopped", safety_stop=read(safety_stop),
                    safety_stop_sha256=sha(safety_stop))
    # Continuous courses can display their result before the SDK socket closes.
    # Attribute these frames only to the pinned course and its original client.
    terminal_views = []
    request = folder / "terminal_recovery_request.json"
    client_file = folder.parent.parent / "client.json"
    config_file = execution_file.with_name("config.json")
    config = read(config_file) if config_file.is_file() else {}
    terminal_preview = (summary["scene"] in {"lianxu", "lianxu2", "lianxu3", "lianxu4", "lianxu5"}
                        and config.get("scene") == summary["scene"] and config.get("candidate") == receipt["revision"]
                        and execution.get("stop_reason") == "terminal_ack_watchdog"
                        and not execution.get("escape_event") and request.is_file() and client_file.is_file()
                        and read(request).get("terminal_skip_frame_send_completed") is True)
    if terminal_preview:
        client = read(client_file).get("pid")
        terminal_views = [folder / view["file"] for view in execution.get("terminal_wait_views", [])
                          if view.get("client_pid") == client and client and view.get("after_request_s", 0.) >= 4.0
                          and view.get("utc_epoch_s", 0.) >= request.stat().st_mtime
                          and view.get("file") in {f"terminal-wait-window-{i}.png" for i in (1, 2, 3)}]
        receipt["terminal_request_sha256"] = sha(request)
        receipt["ui_captured_before_cleanup"] = True
    if (finish.get("sdk_event") != "platform_end" or finish.get("local_break")
            or (execution.get("stop_reason") and not terminal_preview)):
        return dict(receipt,status="not_naturally_settled")
    if not receipt["revision"] or not fingerprints:
        return dict(receipt,status="missing_source_attribution")
    log = folder/"Player.log"
    if log.is_file():
        totals = LOG_TOTAL.findall(log.read_text(encoding="utf-8", errors="replace"))
        receipt["player_log_sha256"] = sha(log)
        if totals and not terminal_preview:
            score = float(totals[-1])
            if (0 <= score <= ceiling and summary.get("official_score") == score
                    and "Player.log" in str(summary.get("score_source"))):
                return dict(receipt,status="verified",score=score,source="player_log")
            return dict(receipt,status="unattributed_log_total", observed_log_total=score)
    files = (sorted({image for image in terminal_views if image.is_file()}) if terminal_preview
             else sorted(folder.glob("original-window-*.png")))
    receipt["windows"] = []
    if len(files) < 2:
        return dict(receipt,status="insufficient_original_windows")
    try:
        engine = engine or rapid_engine()
        receipt["recognizers"] = ["RapidOCR " + version("rapidocr-onnxruntime"), "Windows.Media.Ocr"]
        with TemporaryDirectory(prefix="aic-settlement-") as temp:
            crops = []
            for f in files:
                image = score_window(f)
                output, _ = engine(image)
                hits = [(compact(str(row[1])),float(row[2])) for row in output or []]
                matches = [(TOTAL.fullmatch(txt),conf) for txt,conf in hits]
                scores = [(m.group(1),conf) for m,conf in matches if m and math.isfinite(conf) and conf >= .94]
                ended = any(txt == "测试结束" and conf >= .92 for txt,conf in hits)
                rapid_numeric = []
                if ended and not scores:
                    cropped_output, _ = engine(score_window(f, numeric=True))
                    rapid_numeric = [(compact(str(row[1])), float(row[2])) for row in cropped_output or []]
                    scores = [(txt, conf) for txt, conf in rapid_numeric
                              if DIGITS.fullmatch(txt) and math.isfinite(conf) and conf >= .94]
                receipt["windows"].append(dict(file=f.name, sha256=sha(f), rapidocr_lines=hits,
                                                rapidocr_numeric_lines=rapid_numeric,
                                                end_heading=ended, rapidocr_score=scores[0][0] if len(scores)==1 else None,
                                                rapidocr_confidence=scores[0][1] if len(scores)==1 else None))
                dest = Path(temp)/f.name
                dest.write_bytes(cv2.imencode(".png",image)[1].tobytes())
                crops.append(dest)
            native = windows_read(crops)
            numeric_crops = []
            for original in files:
                if native_score(native.get(original.name,""))[0] is not None:
                    continue
                dest = Path(temp)/("digits-"+original.name)
                dest.write_bytes(cv2.imencode(".png",score_window(original,numeric=True))[1].tobytes())
                numeric_crops.append(dest)
            if numeric_crops:
                native.update(windows_read(numeric_crops))
            contrast_crops = []
            for digits in numeric_crops:
                if native_digits(native.get(digits.name)):
                    continue
                # A bright score glyph survives this fixed grayscale mask. It
                # suppresses objects behind the translucent settlement panel.
                gray = cv2.imdecode(np.frombuffer(digits.read_bytes(), np.uint8), cv2.IMREAD_GRAYSCALE)
                contrast = cv2.threshold(gray, 185, 255, cv2.THRESH_BINARY)[1]
                dest = digits.with_name("contrast-" + digits.name)
                dest.write_bytes(cv2.imencode(".png", contrast)[1].tobytes())
                contrast_crops.append(dest)
            if contrast_crops:
                native.update(windows_read(contrast_crops))
    except (ImportError, OSError, subprocess.SubprocessError, ValueError) as exc:
        return dict(receipt,status="recognizer_unavailable", error=f"{type(exc).__name__}: {exc}")
    coherent = set()
    agreed = 0
    for row in receipt["windows"]:
        row["windows_ocr_text"] = native.get(row["file"],"")
        value, match_kind = native_score(row["windows_ocr_text"])
        alternate = native.get("digits-"+row["file"])
        row["windows_ocr_numeric_text"] = alternate
        contrast = native.get("contrast-digits-" + row["file"])
        row["windows_ocr_contrast_text"] = contrast
        if value is None and row["end_heading"]:
            # Preserve boundaries between numeric OCR tokens. A separate
            # leading digit may be a fragment of the adjacent score label.
            match = native_digits(alternate)
            method = "fixed_numeric_region" if match else "contrast_numeric_region"
            match = match or native_digits(contrast, contrast=True)
            if match:
                value = ".".join(match)
                match_kind = method
                if float(value) > ceiling:
                    row["windows_ocr_rejected_numeric_score"] = value
                    value = None
        row["windows_ocr_score"] = value
        row["windows_ocr_match"] = match_kind
        coherent.update(score for score in (row["rapidocr_score"],row["windows_ocr_score"]) if score is not None)
        if row["end_heading"] and row["rapidocr_score"] == row["windows_ocr_score"] and row["rapidocr_score"] is not None:
            agreed += 1
    receipt["joint_frames"] = agreed
    if len(coherent) == 1 and agreed >= 2:
        value = float(next(iter(coherent)))
        if 0 <= value <= ceiling:
            return dict(receipt,status="verified",score=value,source="machine_verified_original_ui",
                        confidence_min=min(row["rapidocr_confidence"] for row in receipt["windows"]
                                           if row["rapidocr_confidence"] is not None))
    return dict(receipt,status="ui_recognition_pending")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folders",nargs="+",type=Path)
    ap.add_argument("--ceiling",required=True,type=float)
    args=ap.parse_args()
    reader = None
    if len(args.folders) > 1:
        try:
            reader = rapid_engine()
        except ImportError:
            pass
    for folder in args.folders:
        receipt = verify(folder,args.ceiling,reader)
        dest = folder/"auto_score.json"
        temporary = dest.with_suffix(".tmp")
        temporary.write_text(json.dumps(receipt,ensure_ascii=False,indent=2)+"\n",encoding="utf8")
        temporary.replace(dest)
        print(json.dumps({k:receipt[k] for k in ("run","status","score","source")},ensure_ascii=False))
