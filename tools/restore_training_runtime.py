"""Restore an archived high-score runtime under a new, byte-verified Git reference."""
import argparse
from contextlib import ExitStack
import hashlib
import json
from pathlib import Path
import re
import subprocess
from zipfile import ZipFile

from run_basic_autonomous import checkout, git, matches

RUNTIME_FILE = re.compile(r"(?:run_scene\.py|aic/[A-Za-z0-9_]+\.py)\Z")


def git_object(root, args, data):
    return subprocess.check_output(["git","-C",str(root),*args],input=data).decode("ascii").strip()


def restore(root, run):
    if Path(run).name!=run:
        raise ValueError("Use an archived run name")
    index = json.loads((root/"logs/historical-sources-afc04bd.json").read_bytes())
    extra = json.loads((root/"logs/historical-source-supplement.json").read_bytes())
    record = index["runs"][run]
    mapping = record["sha256_by_path"]
    summary = json.loads((root/"logs/runs"/run/"summary.json").read_bytes())
    if summary.get("code_file_sha256") != mapping:
        raise ValueError("Archive source manifest differs from the original run")
    files = {}
    with ExitStack() as stack:
        for archive, expected in (
            ("historical-sources-afc04bd.zip",index["archive_sha256"]),
            (Path(extra["supplement_archive"]).name,extra["supplement_archive_sha256"]),
        ):
            path = root/"logs"/archive
            if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
                raise ValueError(f"Archive checksum mismatch: {archive}")
            bundle = stack.enter_context(ZipFile(path))
            files.update((name,bundle.read(name)) for name in set(mapping.values()) & set(bundle.namelist()))
    aic, top = [], []
    for name, digest in sorted(mapping.items()):
        if not RUNTIME_FILE.fullmatch(name) or hashlib.sha256(files[digest]).hexdigest()!=digest:
            raise ValueError("Untrusted runtime path or file hash")
        blob = git_object(root,["hash-object","--stdin","-w"],files[digest])
        filename = Path(name).name
        target = aic if name.startswith("aic/") else top
        target.append(f"100644 blob {blob}\t{filename}\n")
    subtree = git_object(root,["mktree"],"".join(aic).encode("utf8"))
    top.append(f"040000 tree {subtree}\taic\n")
    attributes = git_object(root,["hash-object","--stdin","-w"],b"aic/*.py -text\nrun_scene.py -text\n")
    top.append(f"100644 blob {attributes}\t.gitattributes\n")
    tree = git_object(root,["mktree"],"".join(top).encode("utf8"))
    ref = "refs/heads/codex/replay-"+tree[:14]
    exists = subprocess.run(["git","-C",str(root),"show-ref","--verify","--quiet",ref]).returncode==0
    if exists:
        revision = git(root,"rev-parse",ref)
        if git(root,"rev-parse",revision+"^{tree}")!=tree:
            raise ValueError("Existing replay reference has a different runtime")
    else:
        message = f"Restore byte-matched runtime from archived training run {run}\n\n"
        revision = git_object(root,["commit-tree",tree,"-p",summary["code_revision"]],message.encode("utf8"))
        git(root,"update-ref",ref,revision,"0"*40)
    runtime = checkout(root,revision)
    if not matches(runtime,mapping):
        raise ValueError("Checked-out runtime differs from the archived source bytes")
    return {"source_run":run,"archived_head":summary["code_revision"],"replay_revision":revision,
            "ref":ref,"worktree":str(runtime),"runtime_files":len(mapping)}


if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--main-repo",type=Path,required=True)
    cli.add_argument("runs",nargs="+")
    args = cli.parse_args()
    for name in args.runs:
        print(json.dumps(restore(args.main_repo.resolve(strict=True),name),ensure_ascii=False),flush=True)
