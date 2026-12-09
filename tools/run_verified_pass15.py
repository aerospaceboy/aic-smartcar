"""Run scene 15 from its independently tested Git revision."""
from pathlib import Path
from subprocess import check_output,run
from tempfile import mkdtemp
import argparse
import sys

if __package__:
    from .training_worktrees import training_worktree_directory
else:
    from training_worktrees import training_worktree_directory

ROOT = Path(__file__).resolve().parents[1]
REVISION = "b87ebfdf17f344f2850e9e438e386ba29935292c"
TAG = "train-15-stable-210-152611"
RUNTIME = ("aic", "run_scene.py", "tools/run_pass15.py", "tools/run_pass14.py", "tools/run_l4_settlement_research.py")


def tested_checkout():
    """Open the exact tested tree, sharing only the training supervisor with the main checkout."""
    listing = check_output(["git", "worktree", "list", "--porcelain", "-z"], cwd=ROOT).decode("utf-8")
    for entry in listing.split("\0\0"):
        fields = dict(line.split(" ", 1) for line in entry.split("\0") if " " in line)
        if fields.get("HEAD") == REVISION:
            tree = Path(fields["worktree"])
            if tree.is_dir() and not check_output(
                ["git", "status", "--porcelain", "--", *RUNTIME], cwd=tree,
            ).strip():
                return tree

    if run(["git", "cat-file", "-e", REVISION + "^{commit}"], cwd=ROOT, capture_output=True).returncode:
        run(["git", "fetch", "origin", "tag", TAG], cwd=ROOT, check=True)
    tree = Path(mkdtemp(prefix="aic-pass15-" + REVISION[:7] + "-", dir=training_worktree_directory(listing)))
    run(["git", "worktree", "add", "--detach", str(tree), REVISION], cwd=ROOT, check=True)
    return tree


def main():
    parser = argparse.ArgumentParser(description="Run the frozen scene-15 candidate from the main project.")
    parser.add_argument("--authorized-training", action="store_true", help="launch one official training run")
    args = parser.parse_args()
    tree = tested_checkout()
    print(f"Scene 15 | {REVISION} | {tree}", flush=True)
    command = [sys.executable, str(tree / "tools" / "run_pass15.py"), "--main-repo", str(ROOT)]
    if args.authorized_training:
        command.append("--authorized-training")
    return run(command, cwd=tree).returncode


if __name__ == "__main__":
    sys.exit(main())
