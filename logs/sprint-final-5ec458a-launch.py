from dataclasses import asdict
from importlib.metadata import version
from pathlib import Path
import json
import os
import re
import subprocess
import sys

import aic.scene as scene_module
from aic import params
from aic.params import SceneParams
import run_scene

BASELINE = '5ec458a039e68b5093179276a15b13e151eaa172'
STAGED = Path(__file__).resolve().parent
PROJECT = Path(sys.argv[1]).resolve()
MODEL = PROJECT / 'logs' / 'unified-training-93115bd.json'
IDS = ('01', '02', '16', '21', '22', '24')
PARAM_FLAGS = {
    'v_cruise': '--v-cruise', 'a_lat_max': '--a-lat', 'k_k': '--k-k',
    'smooth_window': '--smooth', 'k_steer': '--k-steer',
    'turn_lookahead': '--turn-lookahead',
}
manifest = json.loads(MODEL.read_bytes())
snapshot = scene_module.code_snapshot()
source_status = subprocess.check_output(
    ['git', 'status', '--porcelain', '--', 'aic', 'run_scene.py'],
    cwd=STAGED, text=True,
).strip()
assert snapshot['revision'] == BASELINE and not source_status and len(snapshot['file_sha256']) == 35
assert len(manifest['runs']) == len(IDS)
assert version('metacar') == '0.4.0'

queue = {}
for scene_id, historical in zip(IDS, manifest['runs'], strict=True):
    name = historical['scene']
    settings = historical['settings']
    launch = historical['launch']
    custom = {field: settings['parameters'][field] for field in PARAM_FLAGS}
    assert asdict(SceneParams(**custom)) == settings['parameters'], name
    assert settings['result_audit']
    assert settings['continuous_recovery'] is None
    assert not settings['signal25_diagnostics'] and not settings['signal25_phase_capture']
    flags = [
        '--scene', name, '--task', settings['task_key'],
        '--rounds', '1', '--no-record', '--tag', f'final-5ec458a-{scene_id}',
        '--timeout', str(settings['requested_timeout_s']),
        '--settlement-wait', str(settings['settlement_wait_s']),
        '--launch-mode', launch['mode'],
    ]
    for field, flag in PARAM_FLAGS.items():
        flags.extend((flag, str(custom[field])))
    if launch['mode'] == 'plain':
        flags.extend(('--launch-throttle', str(launch['plain_throttle'])))
    else:
        assert launch['mode'] == 'pulse' and launch['plain_throttle'] == params.PLAIN_LAUNCH_THR
    queue[scene_id] = {
        'scene': name, 'args': flags, 'prior_run': historical['run'],
        'prior_task_time_s': historical['seconds'],
        'expected_score': historical['score'],
        'evidence': historical['evidence'],
    }

if len(sys.argv) == 2:
    print(json.dumps({'source': snapshot, 'runs': queue}, ensure_ascii=False))
    raise SystemExit(0)

scene_id = sys.argv[2]
assert os.environ.get('AIC_FINAL_PORT_RELEASE') == BASELINE
assert sys.argv[3:] == []
active = subprocess.run(
    ['tasklist', '/FI', 'IMAGENAME eq SmartCar.exe', '/FO', 'CSV', '/NH'],
    capture_output=True,
    text=True,
    encoding='utf-8',
    errors='replace',
    check=True,
)
if re.search(r'(?im)^"SmartCar\.exe",', active.stdout):
    raise SystemExit('Final queue stopped because SmartCar.exe is active')
os.environ['AIC_RESULT_AUDIT'] = '1'
staged_runs = STAGED / 'logs' / 'runs'
staged_runs.mkdir(parents=True, exist_ok=True)
scene_module.RUNS = PROJECT / 'logs' / 'runs'
run_scene.RUNS = staged_runs
sys.argv = [str(STAGED / 'run_scene.py'), *queue[scene_id]['args']]
raise SystemExit(run_scene.main())
