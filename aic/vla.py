"""多模态 VLA 场景离线候选链路：图像预处理 / 中文指令解析 / 违规结果构造。

设计约束（与主代理约定）：
  - 纯离线：只依赖标准库 + numpy/opencv + 已安装的 metacar 数据模型，
    不联网、不下载模型、不调用在线 API、不自动安装依赖。
  - 真机帧由主代理从 ``SceneAPI.main_loop()`` 的 ``frames: list[CameraFrame]`` 传入；
    本模块只做可单测的解析/预处理，不启动仿真器、不占用 5061/5063。
  - OCR 后端可插拔：无 OCR 依赖时用 :class:`StubOCR` 跑通链路，
    :class:`TesseractOCR` 仅在 pytesseract 已安装时可用。

SDK 输出约定（metacar 0.4.0 ``models.py``）：
  ``VLATextOutput(ocr_text, time_phrase, location_phrase, action_phrase)``
  ``ParkingResult(violating_sticker_ids)``
  ``FunctionZoneResult(violations=[FunctionZoneViolation(rule_code, sticker_ids)])``
  以上对象通过 ``api.set_vehicle_control(vc, vla_extension=VLAExtensionOutput(...))`` 下发。
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Protocol, runtime_checkable

import cv2
import numpy as np
from metacar import (
    FunctionZoneResult,
    FunctionZoneViolation,
    ParkingResult,
    VLATextOutput,
)

__all__ = [
    "OCRBackend",
    "PreprocessedImage",
    "StubOCR",
    "TesseractOCR",
    "TextInstruction",
    "deskew",
    "parse_function_zone_rules",
    "parse_instruction",
    "parse_parking_violations",
    "read_frames",
    "save_debug",
    "to_vla_output",
]


# ---------------------------------------------------------------- 图像预处理


def read_frames(frames) -> np.ndarray | None:
    """取第一张有效帧并做「灰度 -> 自适应阈值」预处理。

    :param frames: ``list[CameraFrame]``（取其 ``.frame``），也兼容直接传 ndarray 列表。
    :return: 单通道 uint8 二值图；没有有效帧时返回 ``None``。
    """
    if frames is None:
        return None
    if isinstance(frames, np.ndarray):
        return _threshold(frames) if frames.size else None
    for item in frames:
        img = getattr(item, "frame", item)
        if img is not None and getattr(img, "size", 0):
            return _threshold(img)
    return None


def _threshold(img) -> np.ndarray:
    img = np.asarray(img)
    if img.ndim == 3:
        if img.shape[2] == 1:
            img = img[:, :, 0]
        else:
            img = cv2.cvtColor(
                img, cv2.COLOR_BGRA2GRAY if img.shape[2] == 4 else cv2.COLOR_BGR2GRAY
            )
    if img.dtype != np.uint8:
        img = np.clip(img, 0, 255).astype(np.uint8)
    return cv2.adaptiveThreshold(
        img, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, 31, 10
    )


def yellow_board_candidates(image: np.ndarray) -> list[tuple[int, int, int, int]]:
    """Find substantial rectangular yellow patches for camera OCR inspection."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (12, 80, 80), (42, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        x, y, width, height = cv2.boundingRect(contour)
        area = cv2.contourArea(contour)
        if width >= 30 and height >= 12 and 1.35 <= width / height <= 5 and area / (width * height) >= 0.68:
            candidates.append((area, (x, y, width, height)))
    return [box for _, box in sorted(candidates, reverse=True)[:3]]


def _order_corners(pts: np.ndarray) -> np.ndarray:
    """把任意顺序的 4 点排成 tl, tr, br, bl（sum/diff 启发式）。

    ponytail: 45° 菱形等极端旋转会判错角点；真实前视相机不会出现，需要时换
    ``cv2.minAreaRect`` + 角度排序。
    """
    s = pts.sum(axis=1)
    d = np.diff(pts, axis=1).ravel()  # y - x：右上最小，左下最大
    return np.array(
        [pts[np.argmin(s)], pts[np.argmin(d)], pts[np.argmax(s)], pts[np.argmax(d)]],
        dtype=np.float32,
    )


class PreprocessedImage:
    """透视校正与调试图落盘（中文路径安全）。"""

    @staticmethod
    def deskew(img: np.ndarray, corners) -> np.ndarray:
        """4 点透视校正：把 ``corners`` 围成的四边形拉正为矩形。

        :param corners: 4 个 ``(x, y)`` 点，顺序任意。
        :raises ValueError: 角点数不为 4 或校正后退化（宽/高 < 2 px）。
        """
        pts = np.asarray(corners, dtype=np.float32)
        if pts.shape != (4, 2):
            raise ValueError(f"deskew 需要 4 个 (x,y) 点，收到 shape={pts.shape}")
        ordered = _order_corners(pts)
        tl, tr, br, bl = ordered
        w = int(round(max(np.linalg.norm(br - bl), np.linalg.norm(tr - tl))))
        h = int(round(max(np.linalg.norm(tr - br), np.linalg.norm(tl - bl))))
        if w < 2 or h < 2:
            raise ValueError(f"透视校正退化：w={w}, h={h}, corners={pts.tolist()}")
        dst = np.array([[0, 0], [w - 1, 0], [w - 1, h - 1], [0, h - 1]], np.float32)
        matrix = cv2.getPerspectiveTransform(ordered, dst)
        return cv2.warpPerspective(img, matrix, (w, h))

    @staticmethod
    def save_debug(path, img: np.ndarray) -> Path:
        """用 ``cv2.imencode`` + ``Path.write_bytes`` 落盘，兼容中文路径。"""
        p = Path(path)
        if not p.suffix:
            p = p.with_suffix(".png")
        ok, buf = cv2.imencode(p.suffix, img)
        if not ok:
            raise ValueError(f"图像编码失败：{p}")
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(buf.tobytes())
        return p


# 任务要求的是「PreprocessedImage 辅助函数」，模块级别名便于直接调用。
deskew = PreprocessedImage.deskew
save_debug = PreprocessedImage.save_debug


# ---------------------------------------------------------------- 中文指令解析

_ACTIONS = ("去到", "前往", "驶向", "停到", "停在", "到达", "抵达", "开往")

# 时间：100秒内 / 2分钟内 / 半分钟内 / 1.5分钟 / 100秒 / 两分钟内（后缀可省略）
_CN_NUM = {
    "一": 1.0,
    "二": 2.0,
    "两": 2.0,
    "三": 3.0,
    "四": 4.0,
    "五": 5.0,
    "六": 6.0,
    "七": 7.0,
    "八": 8.0,
    "九": 9.0,
    "十": 10.0,
}
_TIME_RE = re.compile(
    r"在?(?P<num>\d+(?:\.\d+)?|半|[一二两三四五六七八九十])"
    r"(?P<unit>分钟|分|秒钟|秒)(?:时间限制内|以内|之内|内)?"
)
_ACTION_RE = re.compile("|".join(_ACTIONS))
_CLAUSE_END_RE = re.compile(r"[，,。.;；!?！？、\n\r:：]")
_STRIP_CHARS = " \t\r\n\"'“”‘’（）()[]【】<>《》"
_PARKING_SEARCH_RE = re.compile(
    r"(?P<verb>找到|寻找|查找|选择|驶入|停入)"
    r"(?P<place>[^，,。.;；!?！？、:：]{0,35}?(?:停车位|泊车位|车位|泊位|停车区))"
    r"(?:(?:并|然后)?(?:完成)?(?P<park>停车|泊车|停稳))?"
)
_PARKING_SUFFIX_RE = re.compile(r"(?:并(?:完成)?|后)?(?:停车|泊车|停稳)$")
_PARKING_AT_DESTINATION_RE = re.compile(
    r"^[，,。;；、:：]*(?P<link>并且|然后|随后|再|后|并)?(?P<action>(?:完成)?(?:停车|泊车|停稳))"
    r"(?=$|[，,。;；!?！？、]|并且|且|全程|行驶|车速|时速|限速|不得超)"
)
_INSTRUCTION_CLAUSES_RE = re.compile(r"[，,。;；!?！？、]+|(?<!\d)\.|\.(?!\d)")
_SPEED_VALUE_RE = re.compile(
    r"\d+(?:[.．]\d+)?(?:km[/／]h|m[/／]s|(?:公里|千米)(?:每|[/／])小时|米(?:每|[/／])秒)",
    re.IGNORECASE,
)
_SPEED_BOUND_RE = re.compile(
    r"限速|限制|上限|下限|不得|不可|不许|请勿|禁止|不超过|不高于|不低于|"
    r"小于|大于|低于|高于|至少|至多|以下|以内|[<≤＜>≥＞]"
)
_NO_SPEEDING_RE = re.compile(r"不(?:得|可)?超速|禁止超速")


def _time_seconds(match: re.Match) -> float:
    unit = 60.0 if match.group("unit") in ("分钟", "分") else 1.0
    token = match.group("num")
    if token == "半":
        value = 0.5
    elif token in _CN_NUM:
        value = _CN_NUM[token]
    else:
        value = float(token)
    return value * unit


@dataclass
class TextInstruction:
    """一条中文交通指令的结构化结果。"""

    raw_text: str
    time_phrase: str = ""
    location_phrase: str = ""
    action_phrase: str = ""
    time_seconds: float | None = None


def parse_instruction(text: str) -> TextInstruction:
    """解析「在100秒内前往B栋一单元门口」这类中文指令。

    支持：时间 ``100秒内/2分钟内/半分钟内/1.5分钟``（→ 秒），
    动作 ``去到/前往/驶向/停到/停在/到达/抵达/开往``，
    地点取动作词之后、到下一个标点为止的短语。
    """
    raw = (text or "").strip()
    # OCR 常在汉字间插空格，匹配前先压掉空白；raw_text 仍保留原始文本。
    compact = re.sub(r"\s+", "", raw)
    if not compact:
        return TextInstruction(raw_text=raw)

    tm = _TIME_RE.search(compact)
    time_phrase = tm.group(0) if tm else ""
    time_seconds = _time_seconds(tm) if tm else None

    am = _ACTION_RE.search(compact)
    action_phrase = am.group(0) if am else ""
    location_phrase = ""
    if am:
        tail = compact[am.end():].lstrip(" \t:：，,、")
        location_phrase = _CLAUSE_END_RE.split(tail, maxsplit=1)[0]
        location_phrase = _TIME_RE.sub("", location_phrase).strip(_STRIP_CHARS)
        trailing_action = _PARKING_SUFFIX_RE.search(location_phrase)
        if trailing_action and trailing_action.start() > 0:
            location_phrase = location_phrase[:trailing_action.start()]
    else:
        parking = _PARKING_SEARCH_RE.search(compact)
        if parking:
            location_phrase = parking.group("place")
            action_phrase = parking.group("park") or parking.group("verb")

    return TextInstruction(
        raw_text=raw,
        time_phrase=time_phrase,
        location_phrase=location_phrase,
        action_phrase=action_phrase,
        time_seconds=time_seconds,
    )


def _source_structured_phrases(inst: TextInstruction) -> tuple[str, str]:
    """Extract action constraints around the parsed destination without rewriting OCR."""
    compact = re.sub(r"\s+", "", inst.raw_text)
    time_phrase = inst.time_phrase
    time_match = _TIME_RE.search(compact)
    if time_match and time_match.group() == time_phrase:
        prefix_match = re.search(r"(?:限时|在)[:：]?$", compact[:time_match.start()])
        if prefix_match:
            time_phrase = prefix_match.group() + time_phrase

    movement = _ACTION_RE.search(compact)
    parking_search = None if movement else _PARKING_SEARCH_RE.search(compact)
    if movement:
        action_start, location_start = movement.span()
        action = movement.group()
    elif parking_search:
        action_start = parking_search.start("verb")
        location_start = parking_search.start("place")
        action = parking_search.group("verb")
    else:
        return time_phrase, inst.action_phrase

    location_start = compact.find(inst.location_phrase, location_start) if inst.location_phrase else -1
    if location_start < 0:
        return time_phrase, inst.action_phrase
    tail = compact[location_start + len(inst.location_phrase):]
    park = _PARKING_AT_DESTINATION_RE.match(tail)
    if park:
        link = park.group("link") or "并"
        action += ("，" if link in {"然后", "随后", "再"} else "") + link + park.group("action")
        tail = tail[park.end():]

    prefix = compact[:action_start]
    if time_phrase:
        prefix = prefix.replace(time_phrase, "", 1)
    for segment in (prefix, tail):
        for clause in _INSTRUCTION_CLAUSES_RE.split(segment):
            if _NO_SPEEDING_RE.search(clause) or (_SPEED_VALUE_RE.search(clause) and _SPEED_BOUND_RE.search(clause)):
                action += "，" + clause
    return time_phrase, action


def to_vla_output(inst: TextInstruction, *, structured_phrases: bool = False) -> VLATextOutput:
    """把结构化指令转成 SDK 下发的 ``VLATextOutput``。"""
    time_phrase, action_phrase = (
        _source_structured_phrases(inst) if structured_phrases else (inst.time_phrase, inst.action_phrase)
    )
    return VLATextOutput(
        ocr_text=inst.raw_text,
        time_phrase=time_phrase,
        location_phrase=inst.location_phrase,
        action_phrase=action_phrase,
    )


# ---------------------------------------------------------------- 违规结果解析

# 贴纸 ID 形态：B-01 / B01 / C-02（大写化便于 OCR 大小写抖动时去重）
_ID_RE = re.compile(r"[A-Za-z]{1,4}\s*[-_]?\s*\d{1,4}")
_FW_DASH = str.maketrans({"－": "-", "—": "-", "–": "-"})


def _clean_id(token) -> str:
    t = str(token).strip().strip(_STRIP_CHARS)
    t = re.sub(r"\s*([-_])\s*", r"\1", t)  # 去掉连字符两侧空格
    t = re.sub(r"\s+", "", t)
    return t.upper()


def _as_id_list(text_or_ids: str | Iterable[str] | None) -> list[str]:
    """把文本或 ID 可迭代对象归一化为 ID 列表（不做去重）。"""
    if text_or_ids is None:
        return []
    if isinstance(text_or_ids, str):
        text = text_or_ids.translate(_FW_DASH)
        found = _ID_RE.findall(text)
        if found:
            return [_clean_id(x) for x in found]
        # 纯数字等无字母前缀的 ID：按分隔符切开后只保留 ASCII token
        return [
            _clean_id(x)
            for x in re.split(r"[,，;；、\s]+", text)
            if re.fullmatch(r"[A-Za-z0-9_-]+", x)
        ]
    return [_clean_id(x) for x in text_or_ids if x is not None]


def _dedupe(ids: Iterable[str]) -> list[str]:
    """稳定去重：保留每个 ID 首次出现的顺序。"""
    seen: set[str] = set()
    out: list[str] = []
    for i in ids:
        if i and i not in seen:
            seen.add(i)
            out.append(i)
    return out


def parse_parking_violations(
    text_or_ids: str | Iterable[str] | None, *, sort: bool = False
) -> ParkingResult:
    """解析违停贴纸 ID（支持原始 OCR 文本或 ID 列表）。

    默认按「首次出现顺序」稳定去重；``sort=True`` 时再按字典序排序。
    """
    ids = _dedupe(_as_id_list(text_or_ids))
    if sort:
        ids = sorted(ids)
    return ParkingResult(violating_sticker_ids=ids)


# 规则串形如 "R01:C-02;C-01,C-03"，多条规则换行或直接 "R02:..." 分隔
_RULE_RE = re.compile(
    r"(?P<code>[A-Za-z]{1,8}\d{1,4})\s*[:：]\s*"
    r"(?P<ids>.*?)(?=(?:\s*[A-Za-z]{1,8}\d{1,4}\s*[:：])|\Z)",
    re.S,
)


def parse_function_zone_rules(text: str) -> FunctionZoneResult:
    """把功能区规则串解析为 ``FunctionZoneResult``（空贴纸列表的规则会被跳过）。"""
    violations: list[FunctionZoneViolation] = []
    for m in _RULE_RE.finditer(text or ""):
        ids = _dedupe(_as_id_list(m.group("ids")))
        if ids:
            violations.append(
                FunctionZoneViolation(
                    rule_code=m.group("code").upper(), sticker_ids=ids
                )
            )
    return FunctionZoneResult(violations=violations)


# ---------------------------------------------------------------- OCR 后端

_TESSERACT_HINT = (
    "OCR 依赖缺失：未安装 pytesseract（本模块不会自动安装）。"
    "离线安装：在有网机器执行 `pip download pytesseract -d wheels`，"
    "拷贝 wheels 后在本机执行 `pip install --no-index --find-links=wheels pytesseract`；"
    "另需系统级 Tesseract-OCR 引擎与 chi_sim 语言包（官方离线安装包）。"
    "无依赖时可先用 StubOCR 跑通链路。"
)


@runtime_checkable
class OCRBackend(Protocol):
    """OCR 后端协议：输入预处理后的灰度/二值图，返回识别文本。"""

    def read_text(self, image: np.ndarray) -> str: ...


class StubOCR:
    """空 OCR 后端：返回固定文本（默认空串），用于无 OCR 依赖时跑通链路。"""

    def __init__(self, text: str = "") -> None:
        self.text = text

    def read_text(self, image: np.ndarray) -> str:
        return self.text


class TesseractOCR:
    """pytesseract 后端（默认中英文），仅在本机已安装 pytesseract 时可用。"""

    def __init__(self, lang: str = "chi_sim+eng", config: str = "--psm 6") -> None:
        try:
            import pytesseract
        except ImportError as exc:  # 延迟导入：无 OCR 依赖时模块仍可 import
            raise ImportError(_TESSERACT_HINT) from exc
        self._tess = pytesseract
        self.lang = lang
        self.config = config

    def read_text(self, image: np.ndarray) -> str:
        if image is None or not getattr(image, "size", 0):
            return ""
        try:
            return self._tess.image_to_string(
                image, lang=self.lang, config=self.config
            ).strip()
        except self._tess.TesseractNotFoundError as exc:
            raise ImportError(_TESSERACT_HINT) from exc
