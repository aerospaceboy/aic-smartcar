"""Start scene 14 using the exact training version confirmed at 110 points."""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

if __package__:
    from .training_worktrees import training_worktree_directory
else:
    from training_worktrees import training_worktree_directory

ROOT = Path(__file__).resolve().parents[1]
REVISION = "21b6e54ef528964cc0b3236c046e25173e9b889e"
TAG = "train-14-stable-110-144539"
RUNTIME = ("aic", "run_scene.py", "tools/run_pass14.py", "tools/run_l4_settlement_research.py")


def frozen_worktree():
    listing = subprocess.check_output(
        ["git", "worktree", "list", "--porcelain", "-z"], cwd=ROOT,
    ).decode("utf-8")
    for entry in listing.split("\0\0"):
        fields = dict(line.split(" ", 1) for line in entry.split("\0") if " " in line)
        if fields.get("HEAD") != REVISION:
            continue
        tree = Path(fields["worktree"])
        if tree.is_dir() and subprocess.run(
            ["git", "diff", "--quiet", REVISION, "--", *RUNTIME], cwd=tree,
        ).returncode == 0:
            return tree

    available = subprocess.run(["git", "cat-file", "-e", REVISION+"^{commit}"], cwd=ROOT, capture_output=True)
    if available.returncode:
        subprocess.run(["git", "fetch", "origin", "tag", TAG], cwd=ROOT, check=True)
    tree = Path(tempfile.mkdtemp(prefix="aic-pass14-21b6e54-", dir=training_worktree_directory(listing)))
    subprocess.run(["git", "worktree", "add", "--detach", str(tree), REVISION], cwd=ROOT, check=True)
    return tree


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--authorized-training", action="store_true",
                        help="launch the official simulator (default: offline preflight)")
    args = parser.parse_args()
    tree = frozen_worktree()
    print(f"Scene 14 | {REVISION} | {tree}", flush=True)
    argv = [sys.executable, str(tree/"tools"/"run_pass14.py"), "--main-repo", str(ROOT)]
    if args.authorized_training:
        argv.append("--authorized-training")
    return subprocess.run(argv, cwd=tree).returncode


if __name__=="__main__":
    sys.exit(main())
