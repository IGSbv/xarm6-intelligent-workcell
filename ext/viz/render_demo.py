#!/usr/bin/env python3
"""Render the demonstration video from EXPORTED simulation logs (ext_export_demo.m).
Left: new obstacle, NO reaction (ablation). Right: collision-aware brake/replan/resume.
Surrogate-plant data (Octave); not a Simulink recording."""
import sys, os, numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
from multiprocessing import Pool
D = sys.argv[1]; OUT = sys.argv[2]; FPS = 20
R = pd.read_csv(f"{D}/reactive_frames.csv"); A = pd.read_csv(f"{D}/ablation_frames.csv")
RG = pd.read_csv(f"{D}/reactive_geom.csv"); AG = pd.read_csv(f"{D}/ablation_geom.csv")
OB_T = 0.64; OB_C = np.array([0.26, 0.31, 0.3]); OB_H = np.array([0.03, 0.03, 0.3])
GOAL = np.array([0.15, 0.38, 0.30])
def box(ax, c, h, **kw):
    x, y, z = [[c[i]-h[i], c[i]+h[i]] for i in range(3)]
    from itertools import product
    v = np.array(list(product(x, y, z)))
    e = [(0,1),(0,2),(0,4),(1,3),(1,5),(2,3),(2,6),(3,7),(4,5),(4,6),(5,7),(6,7)]
    for a, b in e: ax.plot(*zip(v[a], v[b]), **kw)
def scene(ax, F, G, fi, t, title, trail_col):
    fi = min(fi, int(F.frame.max()))
    ax.cla(); ax.set_xlim(-0.2, 0.7); ax.set_ylim(-0.2, 0.7); ax.set_zlim(-0.05, 0.75)
    ax.view_init(24, -58); ax.set_box_aspect((0.9, 0.9, 0.8))
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z"); ax.tick_params(labelsize=6)
    xx, yy = np.meshgrid([-0.2, 0.7], [-0.2, 0.7]); ax.plot_surface(xx, yy, 0*xx, alpha=0.18, color="saddlebrown")
    if t >= OB_T: box(ax, OB_C, OB_H, color="crimson", lw=1.5)
    g = G[G.frame == fi]; sp = g[g.kind == "sphere"]; jt = g[g.kind == "joint"]
    row = F[F.frame == fi].iloc[0]
    hit = row.clearance < 0
    ax.scatter(sp.x, sp.y, sp.z, s=(sp.r.values*620)**2/9, alpha=0.20, color=("red" if hit else "steelblue"), edgecolors="none")
    ax.plot(jt.x, jt.y, jt.z, "-o", color="k", lw=3, ms=3)
    sub = F[F.frame <= fi]; ax.plot(sub.p_x, sub.p_y, sub.p_z, color=trail_col, lw=1.4)
    ax.plot(F.pr_x, F.pr_y, F.pr_z, ":", color="gray", lw=0.8)
    ax.scatter(*GOAL, marker="*", s=90, color="gold", edgecolors="k")
    if row.payload_true > 0: ax.scatter(sp.x.values[-1], sp.y.values[-1], sp.z.values[-1], s=40, color="darkorange")
    ax.set_title(title + ("   ** COLLISION **" if hit else ""), fontsize=9, color=("red" if hit else "black"))
def frame(i):
    t = i / FPS; fig = plt.figure(figsize=(12.8, 7.2), dpi=100); gs = GridSpec(3, 2, height_ratios=[3.0, 1, 1], hspace=0.45)
    a1 = fig.add_subplot(gs[0, 0], projection="3d"); a2 = fig.add_subplot(gs[0, 1], projection="3d")
    fa = int(round(t*FPS)); fa = min(fa, int(A.frame.max())); fr = min(int(round(t*FPS)), int(R.frame.max()))
    scene(a1, A, AG, fa, t, "Ablation: new obstacle, NO reaction", "tab:red")
    scene(a2, R, RG, fr, t, "Collision-aware: brake, replan, resume", "tab:green")
    rr = R[R.frame == fr].iloc[0]
    fig.suptitle(f"xArm6 workcell (Octave surrogate plant) | t = {t:5.2f} s | state: {rr.state} | payload-adaptive CTC | true payload {rr.payload_true:.1f} kg, estimate {rr.mhat:.2f} kg",
                 fontsize=10)
    b1 = fig.add_subplot(gs[1, 0]); b1.plot(A.t, A.clearance*100, color="tab:red", label="ablation"); b1.plot(R.t, R.clearance*100, color="tab:green", label="replanning")
    b1.axhline(0, color="k", lw=0.6); b1.axvline(t, color="gray"); b1.axvline(OB_T, color="crimson", ls="--", lw=0.8); b1.set_ylabel("min clearance [cm]"); b1.legend(fontsize=7, loc="upper right"); b1.set_xlim(0, R.t.max()); b1.tick_params(labelsize=7)
    b2 = fig.add_subplot(gs[1, 1]); b2.plot(R.t, R.mhat, color="tab:blue", label="estimate"); b2.plot(R.t, R.payload_true, "k--", label="true"); b2.axvline(t, color="gray"); b2.set_ylabel("payload [kg]"); b2.legend(fontsize=7); b2.set_xlim(0, R.t.max()); b2.tick_params(labelsize=7)
    b3 = fig.add_subplot(gs[2, 0]); b3.plot(R.t, R.track_err_deg, color="tab:purple"); b3.axvline(t, color="gray"); b3.set_ylabel("track err [deg]"); b3.set_xlabel("t [s]"); b3.set_xlim(0, R.t.max()); b3.tick_params(labelsize=7)
    b4 = fig.add_subplot(gs[2, 1]); b4.plot(R.t, R.tau_ratio, color="tab:orange"); b4.axhline(1, color="r", lw=0.6); b4.axvline(t, color="gray"); b4.set_ylabel("|tau|/limit"); b4.set_xlabel("t [s]"); b4.set_xlim(0, R.t.max()); b4.tick_params(labelsize=7)
    fig.savefig(f"{OUT}/f_{i:04d}.png"); plt.close(fig); return i
if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True); n = int((R.t.max()+0.5)*FPS)
    with Pool(os.cpu_count()) as p: p.map(frame, range(n), chunksize=4)
    print("frames", n)
