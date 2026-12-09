"""Verify an exact release ZIP, extract separately, and run one MATLAB smoke case."""
from pathlib import Path, PurePosixPath
import csv
import hashlib
import json
import os
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET
import zipfile

ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT / 'deliverables' / '6dof_control_project.zip'
destination = Path(tempfile.mkdtemp(prefix='xarm6_release_verify_'))
digest = hashlib.sha256(ARCHIVE.read_bytes()).hexdigest()
with zipfile.ZipFile(ARCHIVE) as archive:
    names = archive.namelist()
    assert len(names) == len(set(names)), 'Duplicate ZIP members'
    assert {PurePosixPath(n).parts[0] for n in names} == {'6dof'}
    for name in names:
        parts = PurePosixPath(name).parts
        assert not PurePosixPath(name).is_absolute() and '..' not in parts
        assert not any(p in {'.codex', '.git', '__pycache__', 'slprj', 'deliverables'} for p in parts)
        assert not name.endswith(('.slxc', '.pyc', '.asv'))
    assert archive.testzip() is None
    archive.extractall(destination)
project = destination / '6dof'
with (project / 'results/data/archive_manifest.csv').open(encoding='utf-8-sig', newline='') as stream:
    manifest = list(csv.DictReader(stream))
for row in manifest:
    file = project / row['path']
    assert file.is_file() and file.stat().st_size == int(row['bytes']), row['path']
    assert hashlib.sha256(file.read_bytes()).hexdigest() == row['sha256'], row['path']
expected = {'6dof/' + r['path'] for r in manifest} | {'6dof/results/data/archive_manifest.csv'}
assert set(names) == expected, 'ZIP contents differ from manifest'
visual = project / 'robot/processed/xarm6.urdf'
mesh_refs = ET.parse(visual).findall('.//mesh')
mesh_files = set()
for mesh in mesh_refs:
    file = (visual.parent / mesh.attrib['filename']).resolve()
    assert os.path.commonpath([str(project.resolve()), str(file)]) == str(project.resolve())
    assert file.is_file(), str(file)
    mesh_files.add(file)
assert len(mesh_refs) == 14 and len(mesh_files) == 8
assert (project / 'robot/original/LICENSE').stat().st_size > 0
print(f'EXTRACTION_MANIFEST_PASSED: {len(manifest)} hashed files, 14 mesh references / 8 meshes', flush=True)
print(f'Temporary extraction: {project}', flush=True)
matlab = shutil.which('matlab')
assert matlab, 'MATLAB unavailable; extracted numerical smoke is unverified'
log = ROOT / 'results/logs/resume_extracted_smoke_launch.log'
completed = subprocess.run([matlab, '-batch', "addpath('scripts'); verify_packaged_project;", '-logfile', str(log)], cwd=project, check=False)
assert completed.returncode == 0, f'MATLAB smoke failed; see {log}'
smoke_json = project / 'results/data/extracted_smoke_validation.json'
report = json.loads(smoke_json.read_text(encoding='utf-8'))
assert report['status'] == 'PASS' and report['maxSavedRunDifference'] < 1e-10
report.update({'testedArchive': str(ARCHIVE), 'archiveSHA256': digest,
               'manifestVerifiedFiles': len(manifest), 'zipCRCVerified': True,
               'meshReferences': len(mesh_refs), 'uniqueMeshes': len(mesh_files)})
result = ROOT / 'results/data/package_smoke_validation.json'
result.write_text(json.dumps(report, indent=2), encoding='utf-8')
shutil.copy2(project / 'results/data/extracted_smoke_validation.mat', ROOT / 'results/data/package_smoke_validation.mat')
print(json.dumps(report, indent=2), flush=True)
