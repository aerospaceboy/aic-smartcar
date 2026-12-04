"""弯道参数自动扫参 + 首次偏离定位（可重复流程）。

用法：
  python tools/sweep.py --scene rightangleturn --grid k_k=0.3,0.6,1.2 --grid smooth=1.5,3.0

每个组合真实跑一轮场景，输出关键指标表（到达/超时/压线帧/最大横向偏差/最小边界余量/用时），
并按 frames.csv 自动定位「首次偏离参考路径 > 0.8 m」的时刻与控制量，便于一次定位共性失败原因。
"""

from __future__ import annotations

import argparse
import csv
import itertools
import json
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
ROOT = Path(__file__).resolve().parent.parent
RUNS = ROOT / "logs" / "runs"
PY = sys.executable


def parse_grid(items: list[str]) -> dict[str, list[str]]:
    grid = {}
    for it in items:
        k, v = it.split("=", 1)
        grid[k] = v.split(",")
    return grid


def first_deviation(frames_csv: Path, thresh: float = 0.8) -> dict | None:
    with frames_csv.open(encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if abs(float(r["e"])) > thresh:
                return {"t": r["sim_t"], "e": r["e"], "v": r["v"], "steer": r["steer"],
                        "thr": r["thr"], "brk": r["brk"], "a": r["a"], "s": r["s"]}
    return None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default="rightangleturn")
    ap.add_argument("--grid", action="append", default=[], help="name=v1,v2（name 用 CLI 参数名）")
    ap.add_argument("--fixed", action="append", default=[], help="其它固定参数 name=value")
    a = ap.parse_args()

    grid = parse_grid(a.grid)
    keys = list(grid)
    combos = list(itertools.product(*[grid[k] for k in keys])) or [()]
    fixed = {k: v for kv in a.fixed for k, v in [kv.split("=", 1)]}

    rows = []
    for combo in combos:
        tag = "_".join(f"{k}{v}" for k, v in zip(keys, combo))
        cmd = [PY, "-u", "run_scene.py", "--scene", a.scene, "--rounds", "1", "--no-record", "--tag", tag]
        for k, v in list(zip(keys, combo)) + list(fixed.items()):
            cmd += [f"--{k.replace('_', '-')}", v]
        before = {p.name for p in RUNS.iterdir() if p.is_dir()}
        out = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="ignore")
        new = [p for p in RUNS.iterdir() if p.is_dir() and p.name not in before]
        if not new:
            print(f"{tag:40s} 无产出 {out.stdout[-200:]}")
            continue
        d = max(new, key=lambda p: p.name)
        s = json.loads((d / "summary.json").read_text(encoding="utf-8"))
        dev = first_deviation(d / "frames.csv")
        rows.append((tag, s["arrived"], s["task_time_s"], s["lane_cross_frames"], s["max_abs_e_m"],
                     s["a_over_5"], dev, d.name))

    print(f"\n{'tag':40s}{'到达':>5}{'用时':>8}{'压线帧':>7}{'maxE':>7}{'a>5':>5}  首次偏离")
    for tag, arr, t, lane, maxe, over, dev, dname in rows:
        devs = "-" if dev is None else f"t={dev['t']}s e={dev['e']} v={dev['v']} steer={dev['steer']}"
        print(f"{tag:40s}{str(arr):>5}{t:>8.1f}{lane:>7}{maxe:>7.2f}{over:>5}  {devs}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
