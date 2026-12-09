#!/usr/bin/env python3
"""Figures for the extension report, from executed matrix output (results/extension)."""
import sys, pandas as pd, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
D = sys.argv[1]; runs = pd.read_csv(f"{D}/matrix_runs.csv"); S = pd.read_csv(f"{D}/matrix_summary.csv")
C = {"PID": "tab:gray", "CTC_nominal": "tab:orange", "Payload_adaptive_CTC": "tab:green"}
# Fig 1: outcome and tracking by group/controller
fig, ax = plt.subplots(1, 2, figsize=(12, 4.2)); groups = ["S1", "S2", "S3", "S4", "S5", "S6"]; w = 0.27
for j, c in enumerate(C):
    ok = [S[(S.group == g) & (S.controller == c)].successes.sum()/max(1, S[(S.group == g) & (S.controller == c)].runs.sum()) for g in groups]
    ax[0].bar(np.arange(len(groups)) + (j-1)*w, ok, w, color=C[c], label=c)
    r = [S[(S.group == g) & (S.controller == c)].mean_joint_rmse_rad.mean() for g in groups]
    ax[1].bar(np.arange(len(groups)) + (j-1)*w, r, w, color=C[c])
ax[0].set_xticks(range(len(groups))); ax[0].set_xticklabels(groups); ax[0].set_ylabel("success rate (reach goal <0.03 rad)"); ax[0].legend(fontsize=8); ax[0].set_ylim(0, 1.05)
ax[1].set_yscale("log"); ax[1].set_xticks(range(len(groups))); ax[1].set_xticklabels(groups); ax[1].set_ylabel("mean joint RMSE [rad] (executed runs)")
fig.suptitle("Controller comparison across scenario groups (Octave surrogate plant)"); fig.tight_layout(); fig.savefig(f"{D}/figures/fig1_controller_comparison.png", dpi=140)
# Fig 2: payload sweep, goal error and estimator convergence
E = pd.read_csv(f"{D}/figures/estimator_convergence.csv"); fig, ax = plt.subplots(1, 2, figsize=(12, 4.2))
s6 = runs[(runs.group == "S6") & (~runs.scenario.str.contains("step"))]
for c in C:
    q = s6[s6.controller == c].sort_values("payload_true_kg"); ax[0].plot(q.payload_true_kg, q.goal_error_rad, "o-", color=C[c], label=c)
ax[0].axhline(0.03, color="r", ls="--", lw=0.8); ax[0].set_yscale("log"); ax[0].set_xlabel("true payload [kg]"); ax[0].set_ylabel("final goal error [rad]"); ax[0].legend(fontsize=8)
for s, g in E.groupby("scenario"):
    ax[1].plot(g.t, g.mhat, label=s.split("|")[1] if "|" in s else s); 
ax[1].set_xlabel("t [s]"); ax[1].set_ylabel("payload estimate [kg]"); ax[1].legend(fontsize=7); ax[1].set_title("Adaptive estimator (no access to true mass)",fontsize=9)
fig.tight_layout(); fig.savefig(f"{D}/figures/fig2_payload_variation.png", dpi=140)
# Fig 3: safety (min separation) per scenario for dynamic obstacle + static layouts
fig, ax = plt.subplots(figsize=(11, 4)); q = runs[runs.group.isin(["S2", "S3", "S4"])].copy(); q["lab"] = q.group + ":" + q.scenario.str.replace("static_", "").str.replace("_zero_payload", "").str.replace("_unknown_payload", "").str.replace("new_obstacle_during_execution", "dyn").str.replace("new_obstacle_ABLATION_no_reaction", "dyn-NOREACT")
for j, c in enumerate(C):
    z = q[q.controller == c]; ax.scatter(z.lab, z.min_separation_m*100, color=C[c], label=c, s=28, marker=["o", "s", "^"][j])
ax.axhline(0, color="r"); ax.set_ylabel("min separation to obstacles [cm] (<0 = cover penetration)"); ax.tick_params(axis="x", rotation=70, labelsize=7); ax.legend(fontsize=8); fig.tight_layout(); fig.savefig(f"{D}/figures/fig3_min_separation.png", dpi=140)
print("ok")
