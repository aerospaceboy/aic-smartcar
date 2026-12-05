from importlib.metadata import version
from pathlib import Path
import json
import os
import re
import subprocess
import sys

import aic.scene as scene_module
import run_scene

BASELINE = '5ec458a039e68b5093179276a15b13e151eaa172'
STAGED = Path(__file__).resolve().parent
PROJECT = Path(sys.argv[1]).resolve()
run_id = sys.argv[2]
flags = sys.argv[3:]
pinned_manifest = json.loads((STAGED / 'final_queue.json').read_text(encoding='utf-8-sig'))
assert scene_module.code_snapshot() == pinned_manifest['source']
assert version('metacar') == '0.4.0'
assert os.environ.get('AIC_FINAL_PORT_RELEASE') == BASELINE
assert re.fullmatch(r'([012][0-9]|L[1-3])(?:-r2)?', run_id)
assert flags[:1] == ['--scene'] and '--tag' not in flags and '--rounds' not in flags
assert 'l3-guarded-recovery' not in flags
active = subprocess.run(
    ['tasklist','/FI','IMAGENAME eq SmartCar.exe','/FO','CSV','/NH'],
    capture_output=True, text=True, encoding='utf-8', errors='replace', check=True,
)
if re.search(r'(?im)^"SmartCar\.exe",', active.stdout):
    raise SystemExit('Extension stopped because SmartCar.exe is active')

os.environ['AIC_RESULT_AUDIT'] = '1'
staged_runs = STAGED / 'logs' / 'runs'
staged_runs.mkdir(parents=True, exist_ok=True)
scene_module.RUNS = PROJECT / 'logs' / 'runs'
run_scene.RUNS = staged_runs
sys.argv = [
    str(STAGED / 'run_scene.py'), *flags,
    '--rounds', '1', '--no-record', '--tag', f'extension-5ec458a-{run_id}',
]
print('[extension command]', json.dumps([sys.executable, *sys.argv], ensure_ascii=False), flush=True)
raise SystemExit(run_scene.main())
