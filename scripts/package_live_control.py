"""Package only the interactive companion; preserve the research release ZIP."""
from pathlib import Path
import hashlib
import io
import json
import subprocess
import tempfile
import zipfile
import csv
import os
import shutil

ROOT = Path(__file__).resolve().parents[1]
_default = Path(r'C:\Program Files\MATLAB\R2026a\bin\matlab.exe')
MATLAB = next((Path(c) for c in [os.environ.get('MATLAB_EXE'), shutil.which('matlab'), str(_default)]
               if c and Path(c).is_file()), None)
OUT = ROOT / 'deliverables' / 'xarm6_live_control.zip'
TOP = 'xarm6_live_control'
EXCLUDE = {'__pycache__', 'slprj', '.git'}
files = [ROOT / p for p in ['start_live_control.m', 'models/xarm6_live_control.slx',
    'config/project_config.m', 'scripts/load_project_robot.m', 'scripts/package_live_control.py',
    'sources_and_licenses.md', 'docs/robot_selection.md', 'docs/interactive_control.md']]
files += sorted((ROOT / 'interactive').glob('*.m'))
files += [p for p in (ROOT / 'robot').rglob('*') if p.is_file()
          and not any(x in EXCLUDE for x in p.relative_to(ROOT).parts)]
files += [p for p in (ROOT / 'results' / 'interactive').glob('*') if p.is_file()
          and p.suffix.lower() in {'.json', '.mat', '.png', '.log'}
          and p.name not in {'package_validation.json', 'package_smoke.json'}]
files += [ROOT / 'results' / 'logs' / p for p in [
    'live_initial_smoke.log', 'live_initial_smoke_repaired.log',
    'live_verification_launch.log', 'live_solver_benchmark.log',
    'live_verification_final_launch.log']]
assert all(p.is_file() for p in files), [str(p) for p in files if not p.is_file()]
assert not OUT.samefile(ROOT / 'deliverables' / '6dof_control_project.zip') if OUT.exists() else True
payload = {p.relative_to(ROOT).as_posix(): p.read_bytes() for p in files}
payload['README.md'] = (ROOT / 'docs' / 'interactive_control.md').read_bytes()
HEAD = """# Interactive companion verification

This package adds a separate Simulink dashboard to the completed xArm6 study.
The original research model, forty recorded cases and tested study ZIP are preserved
in the source workspace and are not replaced by this companion.

Runtime changes to all six targets, HOLD, MOVE and HOME were tested while the
Simulink simulation ran. Native Dashboard parameter bindings, constraint stop,
torque saturation, finite states, reference velocity/acceleration bounds, and
the live 3D figure were checked. Results and raw logs are in results/interactive.
The ode3 10 ms plant was compared to 5 ms; see solver_comparison.mat/json.
Early builder failures are retained in results/logs and were repaired before
the final verification. Verification uses normal simulation, not a hardware target.

"""
NOTE_TESTED = """The exact archive is separately extracted and smoke-tested by the packaging script;
its external validation JSON binds that test to the archive SHA-256. No post-test
change is made to this ZIP.
"""
NOTE_UNTESTED = """This archive was built without MATLAB available, so the extracted-package MATLAB
smoke test was NOT run for it (CRC, safe extraction and the SHA-256 manifest checks did
run). The interactive verification results above come from the source workspace. To test
this archive, extract it and run addpath('interactive'); verify_live_package in MATLAB R2026a.
"""
NOTE_COMMON = """Reproduce with scripts/package_live_control.py in the complete source workspace, or
run addpath('interactive'); test_live_control in MATLAB from this companion's root to
repeat the interactive functional checks.
"""
payload['PROGRESS.md'] = (HEAD + (NOTE_TESTED if MATLAB else NOTE_UNTESTED) + '\n' + NOTE_COMMON).encode()
manifest = io.StringIO(newline='')
writer = csv.writer(manifest); writer.writerow(['path', 'bytes', 'sha256'])
for name, data in sorted(payload.items()):
    writer.writerow([name, len(data), hashlib.sha256(data).hexdigest()])
payload['manifest.csv'] = manifest.getvalue().encode()
OUT.parent.mkdir(exist_ok=True)
with zipfile.ZipFile(OUT, 'w', zipfile.ZIP_DEFLATED, compresslevel=6) as z:
    for name, data in sorted(payload.items()): z.writestr(f'{TOP}/{name}', data)
with zipfile.ZipFile(OUT) as z:
    assert z.testzip() is None
    names = z.namelist()
    assert len(names) == len(set(names))
    for name in names: assert '..' not in Path(name).parts and name.startswith(TOP + '/')
    extracted = Path(tempfile.mkdtemp(prefix='xarm6_live_verify_'))
    z.extractall(extracted)
project = extracted / TOP
with (project / 'manifest.csv').open(newline='', encoding='utf-8') as f:
    for record in csv.DictReader(f):
        data = (project / record['path']).read_bytes()
        assert hashlib.sha256(data).hexdigest() == record['sha256']
report = {'archive': str(OUT), 'bytes': OUT.stat().st_size, 'files': len(names),
          'sha256': hashlib.sha256(OUT.read_bytes()).hexdigest(),
          'CRC': 'PASS', 'manifest': 'PASS', 'extractedRoot': str(project)}
evidence = ROOT / 'results' / 'interactive' / 'package_smoke.json'
if MATLAB:
    log = ROOT / 'results' / 'logs' / 'live_extracted_smoke.log'
    quote = lambda p: str(p).replace("'", "''")
    cmd = f"addpath('{quote(project / 'interactive')}'); verify_live_package('{quote(evidence)}')"
    completed = subprocess.run([str(MATLAB), '-batch', cmd, '-logfile', str(log)], cwd=project, timeout=240)
    report['matlabExitCode'] = completed.returncode
    report['matlabSmoke'] = json.loads(evidence.read_text()) if evidence.exists() else None
else:
    report['matlabExitCode'] = None
    report['matlabSmoke'] = 'NOT_RUN: MATLAB not found (set MATLAB_EXE or add matlab to PATH)'
(ROOT / 'results' / 'interactive' / 'package_validation.json').write_text(json.dumps(report, indent=2))
if MATLAB:
    assert report['matlabExitCode'] == 0 and report['matlabSmoke']['status'] == 'PASS'
print(json.dumps(report, indent=2))
