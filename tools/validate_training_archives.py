"""Verify archived file layouts and offline CLI startup in a clean directory per run."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from zipfile import ZipFile

LOGS = Path(__file__).resolve().parents[1] / "logs"
CLI_PROBE = """
import argparse, json, pathlib, runpy, sys
def offline(event, args):
    if event in {'socket.connect','socket.bind','subprocess.Popen','os.system','os.startfile'}:
        raise RuntimeError('CLI help attempted an external action: ' + event)
sys.addaudithook(offline)
sys.path.insert(0, str(pathlib.Path.cwd()))
cli_args = json.load(sys.stdin)
sys.argv = ['run_scene.py', *cli_args]
if cli_args != ['--help']:
    original_parse = argparse.ArgumentParser.parse_args
    def verify_parse(parser, *args, **kwargs):
        parsed = original_parse(parser, *args, **kwargs)
        print(json.dumps(vars(parsed), ensure_ascii=False, sort_keys=True))
        raise SystemExit(0)
    argparse.ArgumentParser.parse_args = verify_parse
runpy.run_path('run_scene.py', run_name='__main__')
"""


def check_run(run, mapping, contents, original):
    with TemporaryDirectory(prefix="aic-cli-review-") as temp:
        root = Path(temp).resolve()
        for path, expected in mapping.items():
            target = (root / path).resolve()
            if not target.is_relative_to(root) or target.suffix != ".py":
                raise ValueError("Unexpected source member path")
            target.parent.mkdir(exist_ok=True, parents=True)
            target.write_bytes(contents[expected])
            data = target.read_bytes()
            if hashlib.sha256(data).hexdigest() != expected:
                raise ValueError(f"{run}: {path} failed verification")
            compile(data, path, "exec")
        def probe(args):
            return subprocess.run([sys.executable, "-I", "-B", "-X", "utf8", "-c", CLI_PROBE], cwd=root,
                                  input=json.dumps(args), capture_output=True, timeout=45, encoding="utf-8",
                                  errors="replace")
        process = probe(["--help"])
        ok = process.returncode == 0 and "--scene" in process.stdout and "--help" in process.stdout
        parsed = None
        if original:
            argv = original["argv"]
            start = next(i for i, arg in enumerate(argv) if Path(arg).name == "run_scene.py")
            result = probe(argv[start + 1:])
            if result.returncode:
                raise ValueError(f"{run}: archived CLI failed argument parsing: {result.stderr.strip()}")
            parsed = json.loads(result.stdout)
        return {"run": run, "compiled_exact_source_files": len(mapping), "help_passed": ok,
                "parsed_archived_arguments": parsed,
                "exit_code": process.returncode, "stdout_sha256": hashlib.sha256(process.stdout.encode()).hexdigest(),
                "first_error": None if ok else (process.stderr.strip().splitlines() or ["CLI flags missing"])[-1]}


def validate():
    index = json.loads((LOGS / "historical-sources-afc04bd.json").read_bytes())
    supplement = json.loads((LOGS / "historical-source-supplement.json").read_bytes())
    launch_records = json.loads((LOGS / "historical-launch-recovery.json").read_bytes())["runs"]
    contents = {}
    for path, expected in [(LOGS / "historical-sources-afc04bd.zip", index["archive_sha256"]),
                           (LOGS / Path(supplement["supplement_archive"]).name, supplement["supplement_archive_sha256"])]:
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError(f"Archive changed: {path.name}")
        with ZipFile(path) as z:
            for digest in z.namelist():
                data = z.read(digest)
                if digest != hashlib.sha256(data).hexdigest():
                    raise ValueError("Member digest mismatch")
                contents[digest] = data
    with ThreadPoolExecutor(max_workers=3) as executor:
        futures = [executor.submit(check_run, run, row["sha256_by_path"], contents, launch_records.get(run))
                   for run, row in index["runs"].items()]
        records = [f.result() for f in futures]
    return {"scope": "Isolated CLI import, syntax and --help. Where an actual launch was recovered, the "
                     "original parser processes those arguments and exits immediately after parsing. This "
                     "records parser defaults and flags on today's interpreter; no simulation or policy runs.",
            "python": sys.version, "interpreter": sys.executable, "runs": records}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = validate()
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    passed = sum(row["help_passed"] for row in report["runs"])
    print(f"{passed}/{len(report['runs'])} isolated historical CLI help checks passed")
    raise SystemExit(passed != len(report["runs"]))
