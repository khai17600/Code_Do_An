"""Run existing host tests only; no broker, ROS node or firmware upload is started."""
from pathlib import Path
import datetime
import hashlib
import json
import os
import platform
import subprocess
import sys
import tempfile
from zoneinfo import ZoneInfo

ROOT = Path(__file__).resolve().parents[1]
RUN_DATE = datetime.datetime.now(ZoneInfo('Asia/Ho_Chi_Minh')).strftime('%Y-%m-%d')
OUT = ROOT / 'notes/validation' / RUN_DATE
if OUT.exists():
    OUT = OUT.with_name(RUN_DATE + '-' + datetime.datetime.now(ZoneInfo('Asia/Ho_Chi_Minh')).strftime('%H%M%S'))
ESP = Path('/home/khai/Do_An/Laptop_Pi5/Esp32_CH340_2')
ROBOT = Path('/home/khai/elevator_robot/src/elevator_robot')
OUT.mkdir(parents=True, exist_ok=True)
env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1', ESP_PROJECT_DIR=str(ESP))

def run(name, command):
    result = subprocess.run(command, cwd=ROOT, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    (OUT / f'{name}.log').write_text(result.stdout)
    return {'command': command, 'returncode': result.returncode, 'log': f'{name}.log'}

report = {'date': RUN_DATE, 'python': sys.version, 'platform': platform.platform(),
          'scope': 'host only; original source and tests unchanged', 'runs': {}, 'sha256': {}}
for key, command in [('pytest_version', [sys.executable, '-m', 'pytest', '--version']), ('gcc_version', ['gcc', '--version'])]:
    report['runs'][key] = run(key, command)
report['runs']['pytest'] = run('pytest', [sys.executable, '-m', 'pytest', '-p', 'no:cacheprovider', '-vv',
    '--junitxml=' + str(OUT/'pytest.xml'),
    str(ROBOT/'test/test_elevator_mqtt.py'), str(ROBOT/'test/test_manager_flow.py'),
    str(ROBOT/'test/test_mqtt_cross_language.py')])
with tempfile.TemporaryDirectory(prefix='thesis-esp-host-') as temp:
    binary = str(Path(temp)/'elevator_sync_test')
    report['runs']['c_compile'] = run('c_compile', ['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
        '-I'+str(ESP/'src/mqtt'), str(ESP/'src/mqtt/elevator_sync.c'),
        str(ESP/'test/test_elevator_sync.c'), '-o', binary])
    if report['runs']['c_compile']['returncode'] == 0:
        report['runs']['c_execute'] = run('c_execute', [binary])
for folder, pattern in [(ROBOT/'elevator_robot','*.py'),(ROBOT/'test','test_*.py'),(ROBOT/'test/esp_host','*'),(ESP/'src/mqtt','*'),(ESP/'test','test_elevator_sync.c')]:
    for file in sorted(folder.glob(pattern)):
        if file.is_file(): report['sha256'][str(file)] = hashlib.sha256(file.read_bytes()).hexdigest()
(OUT/'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2))
print(json.dumps({key: value['returncode'] for key,value in report['runs'].items()}))
