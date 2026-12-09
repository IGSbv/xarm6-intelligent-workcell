#!/usr/bin/env python3
"""Build results_analysis.md from the experiment runner's saved CSV/JSON.

Uses only Python's standard library. It never simulates or creates data.
Run after or during scripts/run_all_experiments.m; incomplete scenarios are
explicitly labeled. Use --require-complete for the final 40-run report.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Iterable

EXPECTED = ["PID", "PID_gravity", "Computed_torque", "Estimated_payload_CTC"]
METRICS = [
    ("JointRMSE_Mean_rad", "Mean joint RMSE (rad)"),
    ("CartesianPositionRMSE_m", "Cartesian position RMSE (m)"),
    ("JointMaxAbsError_rad", "Maximum joint error (rad)"),
    ("PeakTorque_MaxJoint_Nm", "Peak applied torque (N m)"),
    ("SaturationFraction", "Saturation time fraction"),
    ("IntegralSquaredTorque_Nm2s", "Integral squared torque (N²m²s)"),
    ("RecoveryTime_s", "Disturbance recovery time (s)"),
    ("PayloadMassEstimateRMSE_kg", "Payload estimate RMSE (kg)"),
    ("PayloadMassEstimateFinal_kg", "Final tail-average estimate (kg)"),
    ("PayloadMassEstimateFinalError_kg", "Final mass estimate error (kg)"),
    ("PayloadMassConvergenceTime_s", "Sustained convergence time (s)"),
]


def number(row: dict, key: str) -> float:
    try:
        x = float(row.get(key, ""))
        return x if math.isfinite(x) else math.nan
    except (TypeError, ValueError):
        return math.nan


def fmt(x: float, digits: int = 5) -> str:
    return "—" if not math.isfinite(x) else f"{x:.{digits}g}"


def fmt_count(x: float) -> str:
    return "—" if not math.isfinite(x) else str(int(round(x)))


def controller_kind(name: str) -> str:
    s = name.lower()
    if "estimated" in s or "adaptive" in s:
        return "adaptive"
    if "computed_torque" in s or "computed torque" in s or s == "ctc":
        return "ctc"
    if s == "pid" or s.startswith("pid_") or s.startswith("pid "):
        return "pid"
    return "other"


def rows_as_markdown(rows: list[dict], scenario: str, feasibility: dict[tuple[str, str], dict]) -> list[str]:
    present = {r.get("Controller", ""): r for r in rows if r.get("Scenario") == scenario}
    names = [n for n in EXPECTED if n in present]
    names += [n for n in present if n not in names]
    out = [f"### `{scenario}`", "", "| Controller | Joint RMSE (rad) | Cartesian RMSE (m) | Max error (rad) | Peak torque (N m) | Saturation | ∫τ²dt (N²m²s) | Recovery (s) | Payload RMSE (kg) | Final mass (kg) | Final mass error (kg) | Convergence (s) | Feasibility | Position violations | Peak actual speed (rad/s) | Source speed exceedance |", "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|"]
    for name in names:
        r = present[name]
        exceed = number(r, "SourceSpeedExceededFraction")
        status = feasibility.get((scenario, name), {})
        status_name = status.get("Status", "")
        pos_viol = number(status, "PositionViolationSamples")
        feasible_label = status_name or ("INFEASIBLE" if math.isfinite(exceed) and exceed > 0 else ("unreported" if not math.isfinite(exceed) else "FEASIBLE"))
        vals = [name] + [fmt(number(r, key)) for key, _ in METRICS] + [feasible_label, fmt_count(pos_viol), fmt(number(status, "MaxActualSpeed_rad_s")) if math.isfinite(number(status, "MaxActualSpeed_rad_s")) else fmt(number(r, "MaxActualJointSpeed_rad_s")), fmt_count(number(status, "SourceSpeedViolationSamples")) if math.isfinite(number(status, "SourceSpeedViolationSamples")) else fmt(exceed)]
        out.append("| " + " | ".join(vals) + " |")
    missing = [n for n in EXPECTED if n not in present]
    if missing:
        out.extend(["", "**Incomplete comparison:** missing " + ", ".join(f"`{n}`" for n in missing) + "."])
    out.append("")
    return out


def write_report(root: Path, require_complete: bool) -> int:
    results = root / "results" / "data"
    source = results / "metrics_summary.csv"
    target = root / "docs" / "results_analysis.md"
    feasibility_rows = []
    feasibility_path = results / "feasibility_summary.csv"
    if feasibility_path.exists():
        try:
            with feasibility_path.open(newline="", encoding="utf-8-sig") as f:
                feasibility_rows = list(csv.DictReader(f))
        except (OSError, csv.Error):
            feasibility_rows = []
    feasibility = {(r.get("Scenario", ""), r.get("Controller", "")): r for r in feasibility_rows}
    target.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    if source.exists():
        try:
            with source.open(newline="", encoding="utf-8-sig") as f:
                rows = list(csv.DictReader(f))
        except (OSError, csv.Error) as exc:
            print(f"SUMMARY_NOT_READABLE: {exc}")
            return 2
    # The runner also saves each finished case before refreshing its aggregate.
    # During long runs, those per-case files can be newer than the summary.
    case_rows = []
    for case_file in results.glob("*_metrics.csv"):
        try:
            with case_file.open(newline="", encoding="utf-8-sig") as f:
                case_rows.extend(csv.DictReader(f))
        except (OSError, csv.Error):
            continue
    if len(case_rows) > len(rows):
        rows = case_rows
    if not rows:
        target.write_text(
            "# Accepted results analysis\n\nThe earlier integral computed-torque run was rejected and archived; see [development findings](development_findings.md). Those provisional values are excluded here. No accepted revised comparison is available yet, so no performance results are reported.\n",
            encoding="utf-8",
        )
        print(f"PENDING: no saved metrics in {results}.")
        return 2 if require_complete else 0
    rows = [r for r in rows if r.get("Scenario") and r.get("Controller")]
    scenarios = list(dict.fromkeys(r["Scenario"] for r in rows))
    groups = {
        s: {r.get("Controller") for r in rows if r.get("Scenario") == s}
        for s in scenarios
    }
    complete = all(set(EXPECTED).issubset(groups[s]) for s in scenarios) and len(scenarios) >= 10
    feasibility_counts = {}
    for r in feasibility_rows:
        key = str(r.get("Status", "")).upper()
        feasibility_counts[key] = feasibility_counts.get(key, 0) + 1
    lines = [
        "# Results analysis",
        "",
        "This report is generated only from saved aggregate/per-case metric CSVs and, when present, robot_validation.json. It contains no simulated or manually entered performance values.",
        "",
        f"**Run status:** {len(rows)} saved controller/scenario rows across {len(scenarios)} scenarios; expected 40 rows across 10 scenarios. **{'Complete' if complete else 'Incomplete'}**.",
        "",
        f"**Canonical feasibility summary:** {feasibility_counts.get('FEASIBLE', 0)} of {len(feasibility_rows)} controller/scenario runs are feasible; {feasibility_counts.get('INFEASIBLE', 0)} are infeasible. Position-limit and speed-limit violations are reported separately below.",
        "",
        "The adaptive comparison below is against nominal computed torque (CTC). Relative change is `(adaptive − nominal CTC) / nominal CTC × 100%`; a negative value indicates a smaller error. The runner marks a run `INFEASIBLE` if any joint position crosses its source bound, any speed exceeds 3.14 rad/s, or peak absolute joint error reaches 2 rad. The 2 rad criterion is a gross-tracking-error screening guard, not a stability test. A run violating these simulation criteria is not thereby classified for hardware safety. Where position bounds are crossed, its RMSE is an extrapolation outside the documented joint domain and is excluded from valid tracking comparisons. The plant has no hard-stop contact or velocity governor to make such extrapolated motion physical. Numerical execution success and the simulation feasibility screen are separate outcomes. Finite signals, torque clipping, and estimator projection/rate checks are separate verification assertions and do not define the canonical feasibility status.",
        "",
        "## Adaptive computed torque versus nominal CTC",
        "",
        "| Scenario | Feasibility | Position violations CTC → adaptive | Joint RMSE: CTC | Joint RMSE: adaptive | Change (%) | Cartesian RMSE: CTC (m) | Cartesian RMSE: adaptive (m) | Change (%) | Peak actual speed CTC → adaptive (rad/s) | Speed violation samples CTC → adaptive | Adaptive estimate RMSE (kg) | Final mass error (kg) | Convergence (s) | Regressor RMS (N m/kg) | Saturation fraction: CTC → adaptive |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for scenario in scenarios:
        chosen = {controller_kind(r["Controller"]): r for r in rows if r["Scenario"] == scenario}
        ctc, ada = chosen.get("ctc"), chosen.get("adaptive")
        if not ctc or not ada:
            lines.append(f"| `{scenario}` | unpaired | — | — | — | — | — | — | — | — | — | — | — | — | — |")
            continue
        def rel(a: float, b: float) -> str:
            return fmt(100 * (b-a) / a, 4) if math.isfinite(a) and math.isfinite(b) and abs(a)>1e-12 else "—"
        jc, ja = number(ctc,"JointRMSE_Mean_rad"), number(ada,"JointRMSE_Mean_rad")
        pc, pa = number(ctc,"CartesianPositionRMSE_m"), number(ada,"CartesianPositionRMSE_m")
        fc, fa = feasibility.get((scenario, ctc["Controller"]), {}), feasibility.get((scenario, ada["Controller"]), {})
        ec, ea = number(fc,"SourceSpeedViolationSamples"), number(fa,"SourceSpeedViolationSamples")
        pcv, pav = number(fc,"PositionViolationSamples"), number(fa,"PositionViolationSamples")
        if not math.isfinite(ec): ec = number(ctc,"SourceSpeedExceededFraction")
        if not math.isfinite(ea): ea = number(ada,"SourceSpeedExceededFraction")
        infeasible = ((math.isfinite(ec) and ec > 0) or (math.isfinite(ea) and ea > 0)
                      or (math.isfinite(pcv) and pcv > 0) or (math.isfinite(pav) and pav > 0)
                      or str(fc.get("Status", "")).upper() == "INFEASIBLE"
                      or str(fa.get("Status", "")).upper() == "INFEASIBLE")
        pair_status = "INFEASIBLE" if infeasible else "feasible" if math.isfinite(ec) and math.isfinite(ea) else "unreported"
        joint_change, cart_change = ("n/a (constraint infeasible)" if infeasible else rel(jc,ja)), ("n/a (constraint infeasible)" if infeasible else rel(pc,pa))
        lines.append("| " + " | ".join([
            f"`{scenario}`", pair_status, f"{fmt_count(pcv)} → {fmt_count(pav)}", fmt(jc), fmt(ja), joint_change, fmt(pc), fmt(pa), cart_change,
            f"{fmt(number(fc,'MaxActualSpeed_rad_s')) if math.isfinite(number(fc,'MaxActualSpeed_rad_s')) else fmt(number(ctc,'MaxActualJointSpeed_rad_s'))} → {fmt(number(fa,'MaxActualSpeed_rad_s')) if math.isfinite(number(fa,'MaxActualSpeed_rad_s')) else fmt(number(ada,'MaxActualJointSpeed_rad_s'))}",
            f"{fmt_count(ec)} → {fmt_count(ea)}",
            fmt(number(ada,"PayloadMassEstimateRMSE_kg")), fmt(number(ada,"PayloadMassEstimateFinalError_kg")),
            fmt(number(ada,"PayloadMassConvergenceTime_s")), fmt(number(ada,"ReferencePayloadRegressorRMS_Nm_per_kg")),
            f"{fmt(number(ctc,'SaturationFraction'))} → {fmt(number(ada,'SaturationFraction'))}",
        ]) + " |")
    lines.extend(["", "A missing value means the CSV field is absent or the metric was not defined for that run (for example, recovery time outside an active disturbance case). In infeasible pairs, percent changes are deliberately withheld: the raw RMSEs do not establish feasible tracking quality. Any position-bound or source-speed violation, or a peak tracking error at or above 2 rad, triggers the documented simulation screening failure even if the numerical simulation completed.", "", "## Measured rows by scenario", ""])
    for scenario in scenarios:
        lines.extend(rows_as_markdown(rows, scenario, feasibility))

    # Directly summarize the two targeted mismatch checks, without implying causation.
    def scenario_row(token: str, kind: str):
        s = next((s for s in scenarios if token in s.lower()), None)
        if s is None:
            return None, None
        return s, next((r for r in rows if r["Scenario"] == s and controller_kind(r["Controller"]) == kind), None)

    lines.extend(["## Noise and plant-mismatch observations", ""])
    for token, label in [("noisy", "Sensor-noise scenario"), ("mismatch", "Plant-parameter mismatch scenario")]:
        scenario, ada = scenario_row(token, "adaptive")
        _, ctc = scenario_row(token, "ctc")
        if scenario is None:
            lines.append(f"- {label}: no matching scenario row is present.")
        elif ada is None or ctc is None:
            lines.append(f"- {label} (`{scenario}`): adaptive/CTC pair incomplete.")
        else:
            lines.append(
                f"- {label} (`{scenario}`): joint RMSE CTC {fmt(number(ctc,'JointRMSE_Mean_rad'))} rad, "
                f"adaptive {fmt(number(ada,'JointRMSE_Mean_rad'))} rad; adaptive estimate RMSE "
                f"{fmt(number(ada,'PayloadMassEstimateRMSE_kg'))} kg, final mass error "
                f"{fmt(number(ada,'PayloadMassEstimateFinalError_kg'))} kg, saturation fraction "
                f"{fmt(number(ada,'SaturationFraction'))}. These observations apply to this configured run only."
            )
    lines.extend(["", "## Disturbance recovery and actuator constraints", ""])
    pulse = next((s for s in scenarios if "disturbance" in s.lower()), None)
    if pulse:
        lines.extend(rows_as_markdown(rows, pulse, feasibility))
    else:
        lines.append("No disturbance-pulse scenario appears in the saved summary.")
    reduced = next((s for s in scenarios if "torque" in s.lower() or "saturation" in s.lower()), None)
    if reduced:
        lines.extend(rows_as_markdown(rows, reduced, feasibility))
    else:
        lines.append("No specifically labeled reduced-torque scenario appears in the saved summary.")

    validation = results / "robot_validation.json"
    if validation.exists():
        try:
            v = json.loads(validation.read_text(encoding="utf-8"))
            lines.extend(["", "## Robot-dynamics validation record", "", f"- MATLAB release: `{v.get('MATLAB','not recorded')}`", f"- Seed: `{v.get('seed','not recorded')}`", f"- Minimum sampled mass-matrix eigenvalue: `{v.get('minimumMassMatrixEigenvalue','not recorded')}`", f"- Mass-matrix symmetry error: `{v.get('massMatrixSymmetryError','not recorded')}`", f"- Inverse/forward-dynamics consistency error: `{v.get('inverseForwardError','not recorded')}`", f"- Potential-gradient gravity error: `{v.get('potentialGradientGravityError','not recorded')}`", f"- Payload-affine torque error: `{v.get('payloadAffineTorqueError','not recorded')}`"])
        except (OSError, json.JSONDecodeError):
            lines.extend(["", "Robot validation JSON is present but could not be parsed."])

    sensitivity = results / "solver_sensitivity.csv"
    lines.extend(["", "## Solver-step sensitivity", ""])
    if sensitivity.exists():
        try:
            with sensitivity.open(newline="", encoding="utf-8-sig") as f:
                sens = list(csv.DictReader(f))
            lines.extend([
                "The table reports the saved coarse and fine integration results. Controller and sensor sample times are interpreted from the experiment configuration; integration step is the sensitivity variable.",
                "",
                "| Controller | Coarse joint RMSE (rad) | Fine joint RMSE (rad) | Maximum path difference (rad) |",
                "|---|---:|---:|---:|",
            ])
            for r in sens:
                lines.append("| " + " | ".join([
                    r.get("Controller", ""), fmt(number(r,"CoarseJointRMSE_rad")),
                    fmt(number(r,"FineJointRMSE_rad")), fmt(number(r,"MaxJointPathDifference_rad")),
                ]) + " |")
        except (OSError, csv.Error):
            lines.append("Sensitivity CSV exists but could not be parsed.")
    else:
        lines.append("No solver sensitivity CSV is saved yet; numerical sensitivity remains unverified.")

    final_verification = results / "final_verification.json"
    lines.extend(["", "## Clean-session reproduction", ""])
    if final_verification.exists():
        try:
            fv = json.loads(final_verification.read_text(encoding="utf-8"))
            lines.extend([
                f"Final verification status: **{fv.get('status', 'unreported')}**; execution and reproducibility: **{fv.get('executionAndReproducibility', 'unreported')}**.",
                f"Seeded replay maximum difference: `{fmt(number(fv, 'seededRepeatMaxDifference'))}`; comparison runs: `{fv.get('comparisonRuns', 'unreported')}`; seed: `{fv.get('seed', 'unreported')}`.",
                f"The final record lists {len(fv.get('figureFiles', []))} regenerated figure files. The report is built from saved data; see [final_verification.json](../results/data/final_verification.json).",
            ])
        except (OSError, json.JSONDecodeError):
            lines.append("Final verification JSON exists but could not be parsed.")
    else:
        lines.append("No final clean-session verification record is saved yet.")

    lines.extend([
        "",
        "## Interpretation limits",
        "",
        "- Joint RMSE and Cartesian RMSE are different measures; summarize both and avoid treating a smaller joint-space error as proof of better Cartesian performance.",
        "- Integral squared torque is a control-effort measure, not mechanical energy.",
        "- The payload estimator uses the configured torque/encoder-derived signals. Its convergence and any benefit are conditional on excitation, filtering, parameter assumptions, and torque saturation.",
        "- These values describe the simulated model and test matrix, not physical xArm6 performance.",
        "- Numerical solver-step sensitivity is summarized above only if results/data/solver_sensitivity.csv is present.",
        "",
    ])
    target.write_text("\n".join(lines), encoding="utf-8")
    print(f"WROTE {target} ({len(rows)} rows; {'complete' if complete else 'partial'})")
    return 0 if complete or not require_complete else 1


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--require-complete", action="store_true")
    args = parser.parse_args()
    return write_report(args.root.resolve(), args.require_complete)


if __name__ == "__main__":
    raise SystemExit(main())
