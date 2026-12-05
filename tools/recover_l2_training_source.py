"""Rebuild or verify the source bytes fingerprinted at the start of L2 run 165245."""

from __future__ import annotations

import argparse
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
import subprocess
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo


ROOT = Path(__file__).resolve().parents[1]
LOGS = ROOT / "logs"
RUN_SUMMARY = LOGS / "runs/165245_lianxu2_r1/summary.json"
PARTIAL_ARCHIVE = LOGS / "training-source-165245.zip"
ENTRY_PATCH = LOGS / "training-source-165245-entrypoint.patch"
COMPLETE_ARCHIVE = LOGS / "training-source-165245-complete.zip"
ENTRYPOINT = "run_scene.py"
LAUNCH_HEAD = "992e04a826291cd450125373cdb32ce348d0e6a3"


def verify_archive(archive: ZipFile, expected: dict[str, str]) -> dict[str, bytes]:
    entries = archive.namelist()
    if len(entries) != len(expected) or set(entries) != expected.keys():
        raise ValueError("Archive member names differ from the recorded source manifest")
    files = {entry: archive.read(entry) for entry in entries}
    for name, contents in files.items():
        if sha256(contents).hexdigest() != expected[name]:
            raise ValueError(f"Source SHA-256 mismatch: {name}")
    return files


def reconstruct_entrypoint() -> bytes:
    base = subprocess.check_output(["git", "show", f"{LAUNCH_HEAD}:{ENTRYPOINT}"], cwd=ROOT)
    source = base.decode("utf-8").replace("\r\n", "\n")
    patch = ENTRY_PATCH.read_text(encoding="utf-8")
    begin = "*** Begin Patch\n*** Update File: run_scene.py\n@@\n"
    end = "\n*** End Patch"
    if not patch.startswith(begin) or not patch.endswith(end):
        raise ValueError("Unexpected entrypoint patch format")
    chunks = patch[len(begin):-len(end)].split("\n@@\n")
    for chunk in chunks:
        lines = chunk.splitlines()
        if any(not line.startswith((" ", "-", "+")) for line in lines):
            raise ValueError("Unexpected line in entrypoint patch")
        old = "\n".join(line[1:] for line in lines if line.startswith((" ", "-"))) + "\n"
        new = "\n".join(line[1:] for line in lines if line.startswith((" ", "+"))) + "\n"
        if source.count(old) != 1:
            raise ValueError("Archived patch does not identify a unique source location")
        source = source.replace(old, new, 1)
    return source.replace("\n", "\r\n").encode("utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, default=COMPLETE_ARCHIVE)
    parser.add_argument("--verify", action="store_true", help="Check an existing bundle without writing")
    args = parser.parse_args()

    summary = json.loads(RUN_SUMMARY.read_bytes())
    expected = summary["code_file_sha256"]
    if summary["code_revision"] != LAUNCH_HEAD or len(expected) != 30:
        raise ValueError("Unexpected launch head or source manifest for L2 run 165245")

    if not args.verify:
        partial_expected = {name: digest for name, digest in expected.items() if name != ENTRYPOINT}
        with ZipFile(PARTIAL_ARCHIVE) as partial:
            files = verify_archive(partial, partial_expected)
        entry = reconstruct_entrypoint()
        if sha256(entry).hexdigest() != expected[ENTRYPOINT]:
            raise ValueError("Reconstructed run_scene.py does not match the launch fingerprint")
        files[ENTRYPOINT] = entry
        buffer = BytesIO()
        with ZipFile(buffer, "w") as bundle:
            for name, contents in sorted(files.items()):
                bundle.writestr(ZipInfo(name), contents, compress_type=ZIP_DEFLATED)
        with ZipFile(buffer) as bundle:
            verify_archive(bundle, expected)
        with args.archive.open("xb") as output:
            output.write(buffer.getbuffer())

    archive_contents = args.archive.read_bytes()
    with ZipFile(BytesIO(archive_contents)) as bundle:
        verify_archive(bundle, expected)
    print(f"{args.archive}: {len(expected)}/{len(expected)} files verified")
    print(f"Archive SHA-256: {sha256(archive_contents).hexdigest()}")


if __name__ == "__main__":
    main()
