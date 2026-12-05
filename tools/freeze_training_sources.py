"""Recover and verify exact historical driver source bytes against per-run hashes."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import zipfile

ROOT = Path(__file__).resolve().parents[1]


def sha(data):
    return hashlib.sha256(data).hexdigest()


def read_git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT)


def freeze(revision, archive, manifest):
    baseline = json.loads(read_git("show", revision + ":logs/training-baseline-992e04a.json"))
    continuous = json.loads(read_git("show", revision + ":logs/continuous-sprint-score-source.json"))
    runs = {r["run"]: r["id"] for r in baseline["entries"]}
    for run in continuous:
        runs[run] = "L" + run.split("_")[1].removeprefix("lianxu")
    rows = {}
    for run, scene_id in runs.items():
        summary = json.loads(read_git("show", f"{revision}:logs/runs/{run}/summary.json"))
        rows[run] = {"scene_id": scene_id, "recorded_head": summary["code_revision"],
                     "sha256_by_path": summary["code_file_sha256"]}
    wanted = {digest for row in rows.values() for digest in row["sha256_by_path"].values()}
    contents = {}
    origins = {}
    history = read_git("log", "--raw", "--no-renames", "--no-abbrev", "--format=", revision,
                       "--", "aic/*.py", "run_scene.py").splitlines()
    blobs = {line.split()[3] for line in history if line.startswith(b":") and line.split()[3].strip(b"0")}
    for oid in sorted(blobs):
        raw = read_git("cat-file", "blob", oid.decode())
        lf = raw.replace(b"\r\n", b"\n")
        for mode, data in (("git", raw), ("lf", lf), ("crlf", lf.replace(b"\n", b"\r\n"))):
            digest = sha(data)
            if digest in wanted and digest not in contents:
                contents[digest] = data
                origins[digest] = {"git_blob": oid.decode(), "newline_conversion": mode}
    archive_name = "training-source-165245-complete.zip"
    with zipfile.ZipFile(ROOT / "logs" / archive_name) as z:
        for name in z.namelist():
            data = z.read(name)
            digest = sha(data)
            if digest in wanted and digest not in contents:
                contents[digest] = data
                origins[digest] = {"verified_archive": archive_name, "member": name}
    for row in rows.values():
        row["unrecovered_paths"] = [p for p, d in row["sha256_by_path"].items() if d not in contents]
    with zipfile.ZipFile(archive, "w") as z:
        for digest, data in sorted(contents.items()):
            info = zipfile.ZipInfo(digest, date_time=(1980, 1, 1, 0, 0, 0))
            info.create_system = 0  # Preserve the original Windows ZIP member headers.
            z.writestr(info, data, compress_type=zipfile.ZIP_DEFLATED)
    with zipfile.ZipFile(archive) as z:
        for digest in z.namelist():
            if sha(z.read(digest)) != digest:
                raise ValueError("Archive member failed raw-byte verification")
    report = {"baseline": read_git("rev-parse", revision).decode().strip(), "runs": rows, "sources": origins,
              "archive_sha256": sha(archive.read_bytes()),
              "scope": "Driver file set logged per score run. ZIP members are named by raw SHA256. "
              "Use each run's path map to reconstruct. Parameters, launcher and scene assets are separate. "
              "Unknown digests have no substitute."}
    manifest.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    metadata = json.loads((ROOT / "logs/historical-source-supplement.json").read_bytes())
    if report["archive_sha256"] != metadata["baseline_archive_sha256"]:
        raise ValueError("The primary archive does not match the verified supplement's base")
    supplement = ROOT / metadata["supplement_archive"]
    if sha(supplement.read_bytes()) != metadata["supplement_archive_sha256"]:
        raise ValueError("Supplement fingerprint changed")
    with zipfile.ZipFile(supplement) as z:
        for name in z.namelist():
            data = z.read(name)
            if sha(data) != name:
                raise ValueError(f"Supplement member {name} failed verification")
            contents[name] = data
    missing = wanted - contents.keys()
    if missing:
        raise ValueError(f"{len(missing)} required source files unavailable")
    print(f"{len(rows)} complete driver sets; {len(wanted)} distinct byte streams in primary archive + supplement")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("revision")
    parser.add_argument("archive", type=Path)
    parser.add_argument("manifest", type=Path)
    args = parser.parse_args()
    # Validate the entire bundle before publishing either output file.
    from tempfile import TemporaryDirectory
    with TemporaryDirectory(dir=args.archive.parent) as staging:
        package = Path(staging) / "archive.zip"
        index = Path(staging) / "manifest.json"
        freeze(args.revision, package, index)
        package.replace(args.archive)
        index.replace(args.manifest)
