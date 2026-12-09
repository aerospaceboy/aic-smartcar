"""Run scene 25 using its independently tested junction controller and launch settings."""
import argparse
from pathlib import Path
import subprocess
import sys
from tempfile import mkdtemp

if __package__:
    from .training_worktrees import training_worktree_directory
else:
    from training_worktrees import training_worktree_directory

ROOT = Path(__file__).resolve().parents[1]
REVISION = "492d7b05d3f64753759fe9060a0f7ed5ca51612a"
TAG = "train-25-stable-210-180925"
RUNTIME = ("aic", "run_scene.py", "tools/run_signal25.py")


def tested_checkout():
    listing = subprocess.check_output(
        ["git", "worktree", "list", "--porcelain", "-z"], cwd=ROOT,
    ).decode("utf-8")
    for entry in listing.split("\0\0"):
        fields = dict(line.split(" ", 1) for line in entry.split("\0") if " " in line)
        if fields.get("HEAD") != REVISION:
            continue
        tree = Path(fields["worktree"])
        if tree.is_dir() and not subprocess.check_output(
            ["git", "status", "--porcelain", "--", *RUNTIME], cwd=tree,
        ).strip():
            return tree

    found = subprocess.run(
        ["git", "cat-file", "-e", REVISION + "^{commit}"], cwd=ROOT, capture_output=True,
    )
    if found.returncode:
        subprocess.run(["git", "fetch", "origin", "tag", TAG], cwd=ROOT, check=True)
    tree = Path(mkdtemp(prefix="aic-signal25-" + REVISION[:7] + "-", dir=training_worktree_directory(listing)))
    subprocess.run(["git", "worktree", "add", "--detach", str(tree), REVISION], cwd=ROOT, check=True)
    return tree


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--authorized-training", action="store_true", help="launch one supervised training run")
    args = parser.parse_args()
    tree = tested_checkout()
    print(f"Scene 25 | {REVISION} | {tree}", flush=True)
    command = [sys.executable, str(tree / "tools/run_signal25.py"), "--main-repo", str(ROOT)]
    if args.authorized_training:
        command.append("--authorized-training")
    return subprocess.run(command, cwd=tree).returncode


if __name__ == "__main__":
    sys.exit(main())
