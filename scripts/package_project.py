"""Create a checked project archive using only Python's standard library."""
from pathlib import Path
import csv
import hashlib
import json
import zipfile

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "deliverables" / "6dof_control_project.zip"
EXCLUDED = {".codex", ".git", "__pycache__", "slprj", "deliverables"}
SCENARIOS = ["nominal_no_payload", "payload_0p5kg", "payload_2kg", "payload_4kg",
             "wrong_nominal_payload", "disturbance_pulse", "reduced_torque_limits",
             "noisy_sensors", "plant_parameter_mismatch", "cartesian_circle"]
CONTROLLERS = ["PID", "PID_gravity", "Computed_torque", "Estimated_payload_CTC"]
CASE_FILES = {s + "_" + c + suffix for s in SCENARIOS for c in CONTROLLERS
              for suffix in [".mat", "_metrics.csv", "_trace.csv"]}
DATA_RECORDS = {"all_runs.mat", "tuning.mat", "tuning_summary.csv", "antiwindup_ablation.mat",
                "cartesian_reference.mat", "environment_snapshot.json", "feasibility_summary.csv",
                "final_verification.json", "final_verification.mat", "joint_coordinates.csv",
                "metrics_summary.csv", "robot_validation.json", "robot_validation.mat",
                "solver_sensitivity.csv", "failure_sensitivity.csv", "verification.json",
                "verification.mat", "video_validation.json", "video_validation.mat",
                "resume_dataset_audit.json", "resume_dataset_audit.mat", "resume_controller_replay_audit.csv",
                "resume_worker_log_audit.json", "resume_numeric_audit.json"}
DATA_RECORDS |= {f"sensitivity_{k}.mat" for k in range(1, 5)}
DATA_RECORDS |= {f"failure_sensitivity_{k}.mat" for k in range(1, 5)}
DATA_RECORDS |= {f"adaptive_training_scale_{k}.mat" for k in [1, 4, 9, 16]}
FIGURES = {"tracking_" + s + ".png" for s in SCENARIOS} | {
    "feasibility_speed_limits.png", "payload_estimation.png", "representative_cartesian_path.png",
    "representative_disturbance.png", "robot_pose.png", "simulink_architecture.png",
    "summary_joint_rmse.png", "torque_saturation_check.png", "xarm6_cartesian_tracking.mp4"}
LOGS = {"environment.txt", "final_verification_launch.log", "final_verification.txt",
        "final_worker_1_launch.log", "final_worker_2_launch.log", "collection_launch.log",
        "failure_sensitivity_launch.log", "failure_sensitivity.txt", "video_validation.txt",
        "payload_robust_tuning.txt", "robust_retune_launch.log", "worker_collection.txt",
        "resume_dataset_audit.txt", "resume_dataset_audit_launch.log",
        "full_run_launch.log", "full_run_revised_launch.log", "accepted_run_launch.log",
        "smoke_launch.log", "smoke_test.txt", "diagnostic_launch.log", "diagnostic_revised_launch.log",
        "pid_stability.log", "matlab_environment_launch.log"}
DEVELOPMENT_FILES = {s + "_" + c + suffix for s in ["payload_4kg", "reduced_torque_limits"]
                     for c in ["Computed_torque", "Estimated_payload_CTC"]
                     for suffix in [".mat", "_metrics.csv", "_trace.csv"]} | {
                         "metrics_summary.csv", "tuning.mat", "project_config_snapshot.m"}
TOP_FILES = {"README.md", "PROGRESS.md", "sources_and_licenses.md", "run_project.m", ".gitignore"}
SOURCE_EXTENSIONS = {"robot": {".py", ".md", ".stl", ".dae", ".urdf", ".xacro", ".yaml"},
                     "models": {".m", ".slx"}, "controllers": {".m"},
                     "config": {".m", ".json"}, "scripts": {".m", ".py"}, "docs": {".md", ".py"}}


def allowed(path):
    relative = path.relative_to(ROOT)
    if any(p in EXCLUDED for p in relative.parts):
        return False
    parts = relative.parts
    if len(parts) == 1:
        return path.name in TOP_FILES
    if parts[0] in SOURCE_EXTENSIONS:
        return path.suffix.lower() in SOURCE_EXTENSIONS[parts[0]] or relative.as_posix() == "robot/original/LICENSE"
    if len(parts) != 3 or parts[0] != "results":
        return False
    return ((parts[1] == "data" and path.name in DATA_RECORDS | CASE_FILES)
            or (parts[1] == "figures" and path.name in FIGURES)
            or (parts[1] == "logs" and path.name in LOGS)
            or (parts[1] == "development_integral_ctc" and path.name in DEVELOPMENT_FILES))


def record(path):
    return {"path": path.relative_to(ROOT).as_posix(), "bytes": path.stat().st_size,
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def write_manifest(path, paths):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=["path", "bytes", "sha256"])
        writer.writeheader()
        writer.writerows(record(p) for p in paths)


required = ["README.md", "run_project.m", "models/six_dof_control.slx",
            "robot/processed/xarm6.urdf", "robot/processed/xarm6_dynamics.urdf",
            "robot/original/LICENSE", "scripts/run_all_experiments.m",
            "results/data/all_runs.mat", "results/data/metrics_summary.csv",
            "results/data/final_verification.json", "results/data/failure_sensitivity.csv",
            "results/data/resume_dataset_audit.json", "results/data/resume_controller_replay_audit.csv",
            "results/data/video_validation.json", "docs/technical_report.md",
            "results/figures/xarm6_cartesian_tracking.mp4"]
for relative in required:
    path = ROOT / relative
    assert path.is_file() and path.stat().st_size > 0, relative
audit = json.loads((ROOT / "results/data/resume_dataset_audit.json").read_text(encoding="utf-8"))
assert audit["status"] == "PASS" and audit["uniqueCases"] == 40
for source in audit["sources"]:
    assert hashlib.sha256((ROOT / source["path"]).read_bytes()).hexdigest() == source["sha256"], source["path"]

files = sorted(p for p in ROOT.rglob("*") if p.is_file() and allowed(p))
sources = [p for p in files if p.relative_to(ROOT).parts[0] in
           {"robot", "models", "controllers", "config", "scripts", "docs"}
           or p.parent == ROOT]
source_manifest = ROOT / "results/data/source_manifest.csv"
write_manifest(source_manifest, sources)
files = sorted(set(files + [source_manifest]))
archive_manifest = ROOT / "results/data/archive_manifest.csv"
write_manifest(archive_manifest, files)
files.append(archive_manifest)
OUT.parent.mkdir(exist_ok=True)
with zipfile.ZipFile(OUT, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as archive:
    for path in files:
        archive.write(path, "6dof/" + path.relative_to(ROOT).as_posix())
with zipfile.ZipFile(OUT) as archive:
    assert archive.testzip() is None, "Archive CRC failed"
    assert "6dof/robot/original/LICENSE" in archive.namelist()
status = {"archive": str(OUT), "bytes": OUT.stat().st_size, "files": len(files),
          "crc_verified": True, "sha256": hashlib.sha256(OUT.read_bytes()).hexdigest(),
          "source_manifest": str(source_manifest), "archive_manifest": str(archive_manifest),
          "policy": "curated source/assets, 40 final cases, validation outputs, selected labeled development failures; caches and superseded raw matrices omitted"}
(ROOT / "results/data/package_validation.json").write_text(json.dumps(status, indent=2), encoding="utf-8")
print(json.dumps(status, indent=2))
