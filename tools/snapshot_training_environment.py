"""Fingerprint the installed training environment without opening scene assets as game data."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
from datetime import datetime


def digest(path):
    with path.open("rb") as handle:
        return hashlib.file_digest(handle, "sha256").hexdigest()


def packages(interpreter):
    command = (
        "import sys,json,importlib.metadata as m;"
        "print(json.dumps(dict(python=sys.version,executable=sys.executable,"
        "distributions={d.metadata['Name']:d.version for d in m.distributions() if d.metadata['Name']})))"
    )
    return json.loads(subprocess.check_output([str(interpreter), "-I", "-c", command], text=True))


def verify_dependency_files(interpreter, expected):
    # Resolve each file against the environment that actually supplies the distribution.
    script = """
import hashlib, importlib.metadata, json, sys
reports = {}
for name, requirement in json.load(sys.stdin).items():
    dist = importlib.metadata.distribution(name)
    evidence = {}
    for filename in [*requirement['license_files'], *requirement['onnx_weight_sha256']]:
        path = dist.locate_file(filename)
        if path.is_file():
            with path.open('rb') as f:
                evidence[filename] = hashlib.file_digest(f, 'sha256').hexdigest()
        else:
            evidence[filename] = None
    reports[name] = dict(version=dist.version, version_matches=dist.version == requirement['version'],
                         file_sha256=evidence, weights_match={p: evidence[p] == h
                         for p,h in requirement['onnx_weight_sha256'].items()})
print(json.dumps(reports))
"""
    return json.loads(subprocess.check_output([str(interpreter), "-I", "-c", script],
                      input=json.dumps(expected), text=True))


def scene_manifest(folder):
    tree = hashlib.sha256()
    count = size = 0
    for path in sorted(folder.rglob("*"), key=lambda p: p.as_posix()):
        if not path.is_file():
            continue
        before = path.stat()
        relative = path.relative_to(folder).as_posix()
        file_hash = digest(path)
        after = path.stat()
        if (before.st_size, before.st_mtime_ns) != (after.st_size, after.st_mtime_ns):
            raise ValueError(f"Installed package changed during hashing: {relative}")
        tree.update(f"{relative}\0{before.st_size}\0{file_hash}\n".encode("utf-8"))
        count += 1
        size += before.st_size
    if not count:
        raise ValueError(f"Missing installed package: {folder.name}")
    return {"tree_sha256": tree.hexdigest(), "files": count, "installed_bytes": size}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    base = Path(os.environ["APPDATA"]) / "com.i-mylab.metapower-desktop/car"
    registry = base / "downloaded-scenes.json"
    raw = registry.read_bytes()
    scenes = {}
    for name, metadata in sorted(json.loads(raw).items()):
        if name != metadata["scene"] or Path(name).name != name:
            raise ValueError("Unexpected scene registry key")
        scenes[name] = {"version": metadata["version"], "registry_size": metadata["size"],
                        **scene_manifest(base / "scenes" / name)}
    if raw != registry.read_bytes():
        raise ValueError("Training client registry changed during snapshot")
    vla = Path(os.environ["LOCALAPPDATA"]) / "AIC2026/vla-ocr/Scripts/python.exe"
    dependency_file = Path(__file__).resolve().parents[1] / "docs/training-dependencies.json"
    expected = json.loads(dependency_file.read_bytes())
    ocr_only = {"rapidocr-onnxruntime", "onnxruntime"}
    verified_files = verify_dependency_files(sys.executable, {k: v for k, v in expected.items() if k not in ocr_only})
    verified_files.update(verify_dependency_files(vla, {k: v for k, v in expected.items() if k in ocr_only}))
    result = {"captured_local": datetime.now().astimezone().isoformat(), "host": platform.platform(),
              "source": "Installed MetaPower registry and opaque file hashes. Current session only.",
              "registry_sha256": hashlib.sha256(raw).hexdigest(),
              "tree_method": "SHA256 of UTF-8 path NUL decimal size NUL lowercase file SHA256 LF, sorted by path",
              "training_environment": packages(sys.executable), "vla_environment": packages(vla), "scenes": scenes,
              "source_dependency_list_sha256": digest(dependency_file), "dependency_files": verified_files}
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"Verified {len(scenes)} installed packages")
