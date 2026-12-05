"""Seal local score originals and run telemetry without checkout newline conversion."""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile

ROOT = Path(__file__).resolve().parents[1]
LOGS = ROOT / "logs"


def freeze(output):
    def read(name):
        return json.loads((LOGS / name).read_bytes())
    runs = set(read("historical-sources-afc04bd.json")["runs"])
    roster = read("unified-training-5ec458a-roster25.json")
    for row in roster["scenes"]:
        runs.add(row["historical"]["roster_original_proof"]["run"])
        for record in row["candidate_startup_failures"]:
            runs.add(record["run"])
    runs.update(Path(directory).name for directory in roster["search"]["exact_source_run_directories"])
    files = {f for run in runs for f in (LOGS / "runs" / run).iterdir() if f.is_file()
             and (f.suffix in {".json", ".log", ".csv"} or f.name in {"result.jpg", "launch_error.jpg"})}
    for pattern in ["sprint-extension-5ec458a-*.log", "sprint-extension-5ec458a-*.py",
                    "sprint-extension-5ec458a-*.json", "sprint-final-5ec458a-launch.*"]:
        files.update(LOGS.glob(pattern))
    files.add(LOGS / "historical-launch-recovery.json")
    for row in roster["scenes"]:
        for evidence in row["historical"]["roster_original_proof"]["original_evidence"]:
            path = ROOT / evidence["file"]
            if path not in files or hashlib.sha256(path.read_bytes()).hexdigest() != evidence["sha256"]:
                raise ValueError(f"Score evidence missing or changed: {path.name}")
    hashes = {}
    with zipfile.ZipFile(output, "w", compression=zipfile.ZIP_DEFLATED) as z:
        for path in sorted(files):
            data = path.read_bytes()
            name = path.relative_to(ROOT).as_posix()
            hashes[name] = hashlib.sha256(data).hexdigest()
            z.writestr(zipfile.ZipInfo(name), data, compress_type=zipfile.ZIP_DEFLATED)
        z.writestr(zipfile.ZipInfo("raw-sha256.json"), json.dumps(hashes, indent=2).encode())
    with zipfile.ZipFile(output) as z:
        checksums = json.loads(z.read("raw-sha256.json"))
        for name, digest in checksums.items():
            if hashlib.sha256(z.read(name)).hexdigest() != digest:
                raise ValueError(f"Archive failed verification: {name}")
    return {"runs": len(runs), "files": len(hashes), "archive_sha256": hashlib.sha256(output.read_bytes()).hexdigest()}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    print(json.dumps(freeze(args.output)))
