"""Run one supervised turning-policy comparison and preserve its original windows."""
import argparse
from pathlib import Path

from run_ring08 import supervise


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--main-repo", type=Path, required=True)
    ap.add_argument("--authorized-training", action="store_true")
    ap.add_argument("--scene-id", choices=("05", "07", "08", "17"), default="08")
    ap.add_argument("--policy", choices=("baseline", "continuous"), default="continuous")
    args = ap.parse_args()
    scene, cruise, lat, window, lookahead, steer, launch = {
        "05": ("rightangleturn", 4.0, 1.8, 2, 14, 9.0, "pulse"),
        "07": ("lianxuzhuanwan", 4.0, 2.0, 2, 14, 9.0, "pulse"),
        "08": ("huanxingzhuanwan", 7.2, 2.05, 4, 8, 4.5, "plain"),
        "17": ("dingzilukoutongxing", 2.4, 1.8, 2, 14, 4.5, "pulse"),
    }[args.scene_id]
    argv = ["--scene", scene, "--v-cruise", str(cruise), "--a-lat", str(lat), "--smooth", str(window),
            "--turn-lookahead", str(lookahead), "--k-steer", str(steer), "--launch-mode", launch,
            "--launch-throttle", "0.014" if args.scene_id == "08" else "0.013",
            "--timeout", "100", "--rounds", "1", "--settlement-wait", "12", "--no-record",
            "--tag", "turn-" + args.policy]
    return supervise(args, scene, argv, {"AIC_TURN_POLICY": args.policy}, "turn-continuity-research")


if __name__ == "__main__":
    raise SystemExit(main())
