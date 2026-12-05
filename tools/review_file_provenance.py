"""Classify tracked training inputs and trace source changes at an immutable Git tree."""
import argparse
import ast
from collections import Counter
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
SUPPORT = {"__init__", "acceptance", "l2_parking_audit", "l5_junction_survey", "overtake_review",
           "report", "signal25_phase_capture", "signal_diagnostics_25"}
CONFIG = {"environment.yml", "requirements.txt", "requirements_vla.txt"}
DIST = {"cv2": "opencv-python", "PIL": "pillow", "rapidocr_onnxruntime": "rapidocr-onnxruntime"}


def git(*args):
    return subprocess.check_output(["git", "-c", "core.quotepath=false", *args], cwd=ROOT)


def role(name):
    path = Path(name)
    if name.startswith("aic/"):
        return "review-tool" if path.stem in SUPPORT else "experimental-runtime"
    if name in CONFIG:
        return "dependency-declaration"
    if path.suffix == ".py":
        if name.startswith("tests/"):
            return "test"
        if name in {"run_scene.py", "aic_control.py", "tools/run_vla.py"}:
            return "experimental-entry"
        return "training-tool"
    if path.suffix == ".patch":
        return "archived-code-diff"
    if path.suffix == ".zip":
        return "archived-source"
    if name.startswith("logs/"):
        if path.name == "ui_confirmation.json":
            return "participant-score-receipt"
        if path.suffix in {".png", ".jpg"}:
            return "training-image-or-derived-plot"
        return "training-record"
    return "project-record"


def history(revision):
    revisions = {}
    for line in git("log", "--format=@@%H", "--name-only", "--no-renames", revision).decode().splitlines():
        if line.startswith("@@"):
            current = line[2:]
        elif line:
            record = revisions.setdefault(line, [current, current])
            record[0] = current
    return revisions


def review(revision):
    head = git("rev-parse", "--verify", revision + "^{commit}").decode().strip()
    paths = {name.decode(): meta.split()[2].decode() for record in
             git("ls-tree", "-rz", head).split(b"\0") if record for meta, name in [record.split(b"\t", 1)]}
    revisions = history(head)
    packages = json.loads(git("show", head + ":docs/training-dependencies.json"))
    agent_history = git("show", head + ":docs/AGENT_HISTORY.md").decode().splitlines()
    local_imports = {Path(p).stem for p in paths if p.endswith(".py")} | {"aic", "tools", "tests"}
    source, assets = {}, {}
    for name, oid in paths.items():
        kind = role(name)
        if not (name.endswith(".py") or name in CONFIG or kind in {"archived-code-diff", "archived-source"}):
            assets[name] = [kind, oid]
            continue
        raw = git("cat-file", "blob", oid)
        references = set()
        if name.endswith(".py"):
            for node in ast.walk(ast.parse(raw, filename=name)):
                if isinstance(node, ast.Import):
                    references.update(alias.name.split(".")[0] for alias in node.names)
                elif isinstance(node, ast.ImportFrom) and not node.level and node.module:
                    references.add(node.module.split(".")[0])
        external = sorted(DIST.get(ref, ref) for ref in references - sys.stdlib_module_names - local_imports)
        # A matching history entry supports inspection of the change. It does not
        # attribute all lines of a file to the author of the entry.
        name_pattern = re.compile(r"(?<![\w.])" + re.escape(Path(name).name) + r"(?![\w.])")
        mentions = [i for i, line in enumerate(agent_history, 1) if name_pattern.search(line)]
        source[name] = {"role": kind, "git_blob": oid, "git_blob_sha256": hashlib.sha256(raw).hexdigest(),
                        "first_last_change_at_path": revisions[name], "external_imports": external,
                        "history_lines_mentioning_filename": mentions, "student_authorship": "unverified",
                        "ai_evidence": "module-level history only; see docs/MODULE_PROVENANCE.md",
                        "formal_clearance": "unreviewed"}
    return {"revision": head, "source": source, "other_tracked_files": assets,
            "other_file_tuple": ["role", "git_blob"], "categories": dict(Counter(map(role, paths))),
            "dependencies_and_weights": packages, "optional_import_without_license_record": ["pytesseract"],
            "evidence_limits": ["Git commits establish revisions and file history, not individual authorship.",
                "AI participation is documented by module. Attribution within each file is unresolved.",
                "Training imagery, telemetry, derived plots and participant score receipts have distinct origins. "
                "Dataset redistribution permission is unverified. No hidden scene assets are inspected.",
                "Package licenses describe distributions. Check upstream model weights and third-party notices "
                "independently before formal use. External imports include optional test or probe dependencies."]}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("revision")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    result = review(args.revision)
    args.output.write_text(json.dumps(result, ensure_ascii=False, separators=(",", ":")) + "\n", encoding="utf-8")
    print(result["categories"])
