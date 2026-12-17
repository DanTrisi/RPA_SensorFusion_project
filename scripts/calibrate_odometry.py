"""Calibration of the odometry (r_R, r_L, b), of the HTC mounting (d, alpha) and of the gyro
(scale, bias) against the HTC Vive, from three MADS bags:
    straight   both wheels at the same speed     (e.g. giro_15_15)
    spin       wheels at opposite speeds         (e.g. giro_-15_15)
    circle     one wheel still, the other moving (e.g. giro_0_15)

Model (as in async_fusion, onDriver step 1), c = 2 pi / N, N = ticks_per_rev fixed:
    s_R = c r_R n_R,   s_L = c r_L n_L,   s = (s_R + s_L) / 2,   theta = (s_R - s_L) / b
HTC (Htracker_raw = the actual tracker, R its rotation):
    wheel midpoint  p = p_raw - R d,  d = [d_x, d_y, 0] in the tracker frame
                    (the robot uses d = [0.670, 0.3174] for Htracker)
    robot heading   theta = yaw(R) + alpha       (alpha = mounting yaw of the tracker)

The HTC is noisy sample by sample (1-3 cm, 0.01 rad) but has no drift, so every quantity is
estimated by a linear regression over the WHOLE time series, where that noise averages out:
  1. yaw_HTC(t) = P c n_R(t) - Q c n_L(t) + a_bag      all bags  ->  P = r_R / b, Q = r_L / b
     (spin and circle weigh n_R and n_L differently, so P and Q are separable)
  2. s_HTC(t)   = b (c / 2)(P n_R(t) + Q n_L(t)) + a   straight  ->  b, then r_R = P b, r_L = Q b
     s_HTC = raw tracker position projected on the fitted line (d is not needed: yaw ~ const)
  3. p_raw(t)   = p_0 + R(t) d                          spin      ->  d (the midpoint stays still)
  4. alpha = direction of the fitted line - mean HTC yaw while moving, straight
  5. int gyro dt = k yaw_HTC(t) + beta t + a_bag         all bags  ->  scale k, bias beta
95% CIs: moving-block bootstrap of the samples within each bag (blocks of 2 s), so the
autocorrelated residuals are not treated as independent.
Check: encoders-only dead reckoning over each whole bag, nominal vs calibrated, rigidly aligned
to the HTC (best rotation + translation over the whole run, as the absolute trajectory error
ATE), so the noise of a single starting HTC sample (yaw sd ~3 deg) does not decide the result.
HTC samples with fewer than --min-lh lighthouses are dropped.

Usage (from the project root):
    python scripts/calibrate_odometry.py --straight bags/giro_15_15.bag \\
        --spin bags/giro_-15_15.bag --circle bags/giro_0_15.bag
options: -B 500 (bootstrap resamples), --min-lh 4, -o odometry_calibration.png
"""
import argparse
import math
import sys
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from mads_bag import read_bag  # noqa: E402

N_TICKS = 4096
C = 2 * math.pi / N_TICKS
NOMINAL = dict(r_R=0.088, r_L=0.088, b=0.88, d_x=0.670, d_y=0.3174, alpha=0.0, k_gyro=1.0,
               bias_gyro=0.0)
UNITS = dict(r_R="m", r_L="m", b="m", d_x="m", d_y="m", alpha="rad", k_gyro="-",
             bias_gyro="rad/s")
MAX_TICKS_STEP = 1024  # encoder reset threshold, as async_fusion
BLOCK = 20  # HTC samples per bootstrap block (2 s)

BLUE, ORANGE, AQUA, YELLOW, MAGENTA = "#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac"
INK, MUTED, GRID = "#1f2328", "#5b6470", "#e6e8eb"


# ---- data -----------------------------------------------------------------------
def stamp(d):
    return datetime.strptime(d["timestamp"]["$date"], "%Y-%m-%dT%H:%M:%S.%f%z").timestamp()


def load(path, role, min_lh=4):
    """Driver, gyro and HTC of a bag, all resampled at the HTC times (source stamps)."""
    drv, htc, gyr = [], [], []
    for _, topic, d in read_bag(path, {"driver", "htc", "calibrated_imu"}):
        try:
            if topic == "driver":
                drv.append((stamp(d), d["encoders"]["left"], d["encoders"]["right"]))
            elif topic == "calibrated_imu":
                gyr.append((stamp(d), d["gyro"]))
            else:
                htc.append((stamp(d), np.array(d["Htracker_raw"]["pose"]["H"], dtype=float),
                            d.get("n_lighthouses", 4)))
        except (KeyError, TypeError, ValueError):
            continue
    drv, gyr = np.array(sorted(drv)), np.array(sorted(gyr))
    htc.sort(key=lambda h: h[0])
    t_d = drv[:, 0]
    # encoder counts made continuous: a step larger than the threshold is a reset, dropped
    nL = np.concatenate([[0], np.cumsum(_clean(np.diff(drv[:, 1])))])
    nR = np.concatenate([[0], np.cumsum(_clean(np.diff(drv[:, 2])))])
    t = np.array([h[0] for h in htc])
    lh = np.array([h[2] for h in htc])
    keep = (t >= t_d[0]) & (t <= t_d[-1]) & (t >= gyr[0, 0]) & (t <= gyr[-1, 0]) & (lh >= min_lh)
    t = t[keep]
    H = np.array([h[1] for h in htc])[keep]
    G = np.concatenate([[0], np.cumsum(np.diff(gyr[:, 0]) * (gyr[1:, 1] + gyr[:-1, 1]) / 2)])
    return dict(
        name=Path(path).stem, role=role, t=t, t_drv=t_d, nL_drv=nL, nR_drv=nR,
        nL=np.interp(t, t_d, nL), nR=np.interp(t, t_d, nR),
        p_raw=H[:, :2, 3], R=H[:, :2, :2],
        yaw=np.unwrap(np.arctan2(H[:, 1, 0], H[:, 0, 0])),
        G=np.interp(t, gyr[:, 0], G),
    )


def _clean(dn):
    return np.where(np.abs(dn) > MAX_TICKS_STEP, 0, dn)


# ---- estimators -----------------------------------------------------------------
def lstsq(A, y):
    return np.linalg.lstsq(A, y, rcond=None)[0]


def bag_intercepts(bags, idx):
    """One indicator column per bag (each bag has its own unknown starting value)."""
    n = sum(len(i) for i in idx)
    A, row = np.zeros((n, len(bags))), 0
    for j, i in enumerate(idx):
        A[row:row + len(i), j] = 1
        row += len(i)
    return A


def line_fit(bag, i):
    """Direction (unit vector along the travel) and projection of the straight run."""
    P = bag["p_raw"][i]
    ctr = P.mean(0)
    u = np.linalg.svd(P - ctr)[2][0]
    if np.dot(P[-1] - P[0], u) < 0:
        u = -u
    return u, (P - ctr) @ u


def moving(bag, i):
    """Samples where the encoders move (both wheels together at least 1 mm per sample)."""
    ds = np.abs(np.gradient((bag["nL"] + bag["nR"]) / 2 * C * NOMINAL["r_R"]))
    return i[ds[i] > 1e-3]


def estimate(bags, idx):
    """All parameters from the samples idx[j] of every bag j."""
    role = {b["role"]: j for j, b in enumerate(bags)}
    # 1. yaw regression on all bags -> P = r_R / b, Q = r_L / b
    A = np.vstack([np.column_stack([C * b["nR"][i], -C * b["nL"][i]]) for b, i in zip(bags, idx)])
    A = np.hstack([A, bag_intercepts(bags, idx)])
    y = np.concatenate([b["yaw"][i] for b, i in zip(bags, idx)])
    P, Q = lstsq(A, y)[:2]
    # 2. distance along the straight line -> b
    bs, i = bags[role["straight"]], idx[role["straight"]]
    im = moving(bs, i)
    _, s = line_fit(bs, im)
    x = C / 2 * (P * bs["nR"][im] + Q * bs["nL"][im])
    b = lstsq(np.column_stack([x, np.ones_like(x)]), s)[0]
    # 3. spin: p_raw = p0 + R d -> d
    bp, i = bags[role["spin"]], idx[role["spin"]]
    A = np.zeros((2 * len(i), 4))
    A[0::2, 0] = A[1::2, 1] = 1
    A[0::2, 2:] = bp["R"][i, 0, :]
    A[1::2, 2:] = bp["R"][i, 1, :]
    sol = lstsq(A, bp["p_raw"][i].ravel())
    d = sol[2:]
    # 4. alpha: direction of motion - HTC yaw, straight
    u, _ = line_fit(bs, im)
    alpha = math.atan2(u[1], u[0]) - np.angle(np.mean(np.exp(1j * bs["yaw"][im])))
    alpha = math.atan2(math.sin(alpha), math.cos(alpha))
    # 5. gyro: G = k yaw + beta t + a_bag
    A = np.vstack([np.column_stack([b["yaw"][i], b["t"][i] - b["t"][0]]) for b, i in zip(bags, idx)])
    A = np.hstack([A, bag_intercepts(bags, idx)])
    g = lstsq(A, np.concatenate([b["G"][i] for b, i in zip(bags, idx)]))
    return dict(r_R=P * b, r_L=Q * b, b=b, d_x=d[0], d_y=d[1], alpha=alpha, k_gyro=g[0],
                bias_gyro=g[1])


def gyro_bias_per_bag(bag, k):
    """Bias of one bag alone, given the scale k (stability check of the bias)."""
    t = bag["t"] - bag["t"][0]
    A = np.column_stack([t, np.ones_like(t)])
    return lstsq(A, bag["G"] - k * bag["yaw"])


def block_resample(n, rng):
    nb = int(math.ceil(n / BLOCK))
    starts = rng.integers(0, max(1, n - BLOCK), nb)
    return np.sort(np.concatenate([np.arange(s, min(n, s + BLOCK)) for s in starts])[:n])


# ---- checks ---------------------------------------------------------------------
def dead_reckoning(bag, th):
    """Encoders only over the whole bag, from the first HTC pose (midpoint, heading)."""
    i = np.searchsorted(bag["t_drv"], bag["t"][0])
    dl, dr = np.diff(bag["nL_drv"][i:]), np.diff(bag["nR_drv"][i:])
    sR, sL = C * th["r_R"] * dr, C * th["r_L"] * dl
    ds, dth = (sR + sL) / 2, (sR - sL) / th["b"]
    head = bag["yaw"][0] + th["alpha"] + np.cumsum(dth) - dth / 2
    p0 = midpoint(bag, th)[0]
    x = p0[0] + np.concatenate([[0], np.cumsum(ds * np.cos(head))])
    y = p0[1] + np.concatenate([[0], np.cumsum(ds * np.sin(head))])
    th_end = bag["yaw"][0] + th["alpha"] + np.concatenate([[0], np.cumsum(dth)])
    return bag["t_drv"][i:], x, y, th_end


def midpoint(bag, th):
    return bag["p_raw"] - np.einsum("nij,j->ni", bag["R"], [th["d_x"], th["d_y"]])


def align(q, p):
    """Rigid 2D transform (rotation phi, translation) that best maps q onto p (Umeyama)."""
    mq, mp = q.mean(0), p.mean(0)
    U, _, Vt = np.linalg.svd((p - mp).T @ (q - mq))
    Rm = U @ np.diag([1, np.linalg.det(U @ Vt)]) @ Vt
    return Rm, mp - Rm @ mq, math.atan2(Rm[1, 0], Rm[0, 0])


def drift(bag, th, last=3.0):
    """Encoders-only dead reckoning vs HTC, after the best rigid alignment of the whole run
    (so a noisy starting sample does not decide the result): ATE RMS [m], final position
    error [m] and final heading error [rad], averaged over the last `last` seconds."""
    t, x, y, h = dead_reckoning(bag, th)
    q = np.column_stack([np.interp(bag["t"], t, x), np.interp(bag["t"], t, y)])
    pm = midpoint(bag, th)
    Rm, tr, phi = align(q, pm)
    e = q @ Rm.T + tr - pm
    end = bag["t"] >= bag["t"][-1] - last
    he = np.interp(bag["t"], t, h) + phi - (bag["yaw"] + th["alpha"])
    he = np.angle(np.mean(np.exp(1j * he[end])))
    return np.sqrt(np.mean(np.sum(e ** 2, 1))), np.linalg.norm(e[end].mean(0)), he, (Rm, tr)


def style(ax, title, xlabel, ylabel):
    ax.set_title(title, loc="left", fontsize=11, color=INK, fontweight="bold")
    ax.set_xlabel(xlabel, color=MUTED)
    ax.set_ylabel(ylabel, color=MUTED)
    ax.grid(color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#c4c9cf")
    ax.tick_params(colors=MUTED)


# ---- main -----------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--straight", required=True)
    ap.add_argument("--spin", required=True)
    ap.add_argument("--circle", required=True)
    ap.add_argument("-B", type=int, default=500, help="bootstrap resamples")
    ap.add_argument("--min-lh", type=int, default=4, help="drop HTC samples with fewer lighthouses")
    ap.add_argument("-o", default="odometry_calibration.png")
    a = ap.parse_args()
    rng = np.random.default_rng(0)

    bags = [load(a.straight, "straight", a.min_lh), load(a.spin, "spin", a.min_lh),
            load(a.circle, "circle", a.min_lh)]
    for b in bags:
        print(f"{b['role']:8s} {b['name']:14s} {b['t'][-1] - b['t'][0]:6.1f} s, "
              f"{len(b['t'])} HTC samples, dn_L {b['nL'][-1]:+.0f}, dn_R {b['nR'][-1]:+.0f}, "
              f"HTC yaw {b['yaw'][-1] - b['yaw'][0]:+.3f} rad")
    full = [np.arange(len(b["t"])) for b in bags]
    est = estimate(bags, full)
    boot = [estimate(bags, [block_resample(len(b["t"]), rng) for b in bags]) for _ in range(a.B)]
    keys = list(NOMINAL)
    B = np.array([[e[k] for k in keys] for e in boot])
    lo, hi = np.percentile(B, [2.5, 97.5], axis=0)

    print(f"\n{'param':10s} {'nominal':>9s} {'estimate':>10s}   95% CI (block bootstrap, B={a.B})")
    for j, k in enumerate(keys):
        f = math.degrees if k == "alpha" else (lambda v: v)
        u = "deg" if k == "alpha" else UNITS[k]
        print(f"{k:10s} {f(NOMINAL[k]):9.4f} {f(est[k]):10.5f}   [{f(lo[j]):.5f}, {f(hi[j]):.5f}] {u}")
    r_mean = (est["r_R"] + est["r_L"]) / 2
    rr = B[:, 0] / B[:, 1]
    print(f"\nr_R / r_L = {est['r_R'] / est['r_L']:.5f}  [{np.percentile(rr, 2.5):.5f}, "
          f"{np.percentile(rr, 97.5):.5f}];  mean radius {r_mean:.5f} m;  "
          f"|d| = {math.hypot(est['d_x'], est['d_y']):.4f} m (nominal {math.hypot(0.670, 0.3174):.4f})")
    print("gyro bias of each bag alone (given k): " + ", ".join(
        f"{b['name']} {gyro_bias_per_bag(b, est['k_gyro'])[0]:+.4f}" for b in bags) + " rad/s")

    nominal_one = dict(NOMINAL)
    calib_one = dict(est, r_R=r_mean, r_L=r_mean)  # what mads.ini can hold (one radius)
    print("\nencoders-only dead reckoning vs HTC over each whole bag, after the best rigid "
          "alignment:\nATE RMS [cm] / final position error [cm] / final heading error [deg]")
    print(f"{'bag':14s} {'nominal':>22s} {'calibrated':>22s} {'calib., 1 radius':>22s}")
    for b in bags:
        row = []
        for th in (nominal_one, est, calib_one):
            ate, e_p, e_h, _ = drift(b, th)
            row.append(f"{ate * 100:6.1f} {e_p * 100:6.1f} {math.degrees(e_h):+7.2f}")
        print(f"{b['name']:14s} " + "  ".join(f"{r:>22s}" for r in row))
    print(f"\nmads.ini [async_fusion]: wheel_radius = {r_mean:.5f}, wheel_base = {est['b']:.4f}, "
          f"imu.bias = {est['bias_gyro']:.4f}  (gyro scale {est['k_gyro']:.4f} has no key)")

    # ---- figure ---------------------------------------------------------------
    fig = plt.figure(figsize=(16, 10.5))
    gs = fig.add_gridspec(2, 3, height_ratios=[1.2, 1])
    fig.suptitle("Odometry calibration against the HTC: encoders-only dead reckoning over each bag "
                 "(rigidly aligned to the HTC), nominal vs calibrated", fontsize=13, color=INK, x=0.01, ha="left")
    for j, b in enumerate(bags):
        ax = fig.add_subplot(gs[0, j])
        pm = midpoint(b, est)
        ax.plot(pm[:, 0], pm[:, 1], color=INK, lw=1.0, alpha=0.6, label="HTC midpoint (fitted d)")
        for th, c, lab in ((nominal_one, ORANGE, "encoders, nominal"),
                           (est, BLUE, "encoders, calibrated")):
            _, x, y, _ = dead_reckoning(b, th)
            ate, e_p, e_h, (Rm, tr) = drift(b, th)
            xy = np.column_stack([x, y]) @ Rm.T + tr
            ax.plot(xy[:, 0], xy[:, 1], color=c, lw=1.8,
                    label=f"{lab}: ATE {ate * 100:.1f} cm, end {e_p * 100:.1f} cm, "
                          f"{math.degrees(e_h):+.1f} deg")
            ax.plot(xy[-1, 0], xy[-1, 1], "o", color=c, ms=6)
        ax.plot(pm[0, 0], pm[0, 1], "s", color=AQUA, ms=8, label="start")
        ax.set_aspect("equal", adjustable="datalim")
        style(ax, f"{b['role']}: {b['name']} ({b['t'][-1] - b['t'][0]:.0f} s)", "x [m]", "y [m]")
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.13), fontsize=8.5, frameon=False)
    # spin: midpoint with nominal vs fitted d
    bp = bags[1]
    ax = fig.add_subplot(gs[1, 0])
    for th, c, lab in ((nominal_one, ORANGE, "nominal d"), (est, BLUE, "fitted d")):
        pm = midpoint(bp, th)
        rad = np.sqrt(np.mean(np.sum((pm - pm.mean(0)) ** 2, 1)))
        ax.scatter(pm[:, 0], pm[:, 1], s=3, color=c, alpha=0.5,
                   label=f"{lab} = [{th['d_x']:.3f}, {th['d_y']:.3f}] m: RMS radius {rad * 100:.1f} cm")
    ax.set_aspect("equal", adjustable="datalim")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.15), fontsize=8.5, frameon=False,
              markerscale=4)
    style(ax, "Spin: the wheel midpoint must stay still", "x [m]", "y [m]")
    # yaw regression residuals
    ax = fig.add_subplot(gs[1, 1])
    for b, c in zip(bags, (BLUE, ORANGE, AQUA)):
        th_enc = C * (est["r_R"] * b["nR"] - est["r_L"] * b["nL"]) / est["b"]
        res = b["yaw"] - th_enc
        ax.plot(b["t"] - b["t"][0], np.degrees(res - res.mean()), color=c, lw=1,
                label=f"{b['name']}: sd {np.degrees(res.std()):.1f} deg")
    style(ax, "HTC yaw - calibrated encoder yaw", "time [s]", "residual [deg]")
    ax.legend(fontsize=8.5, frameon=False)
    # table
    ax = fig.add_subplot(gs[1, 2])
    ax.axis("off")
    rows = []
    for j, k in enumerate(keys):
        f = math.degrees if k == "alpha" else (lambda v: v)
        u = "deg" if k == "alpha" else UNITS[k]
        rows.append(f"{k:9s} {f(NOMINAL[k]):8.4f} {f(est[k]):9.5f}  [{f(lo[j]):.4f}, {f(hi[j]):.4f}] {u}")
    ax.text(0, 1, "param     nominal  estimate  95% CI\n" + "\n".join(rows) +
            f"\n\nr_R / r_L = {est['r_R'] / est['r_L']:.4f}"
            f"\nmean radius = {r_mean:.5f} m"
            f"\n\nCIs: moving-block bootstrap, blocks of {BLOCK / 10:.0f} s, B = {a.B}",
            va="top", family="monospace", fontsize=9.5, color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(a.o, dpi=140)
    print("saved", a.o)

    # ---- data overview: heading sources and speed, per bag -------------------------
    fig, axs = plt.subplots(2, 3, figsize=(16, 8.5))
    fig.suptitle("Input data: heading change from HTC, encoders and gyro (top), speed of the wheel "
                 "midpoint (bottom)", fontsize=13, color=INK, x=0.01, ha="left")
    for j, b in enumerate(bags):
        t = b["t"] - b["t"][0]
        ax = axs[0, j]
        yaw = b["yaw"] - b["yaw"][0]
        enc = C * (est["r_R"] * b["nR"] - est["r_L"] * b["nL"]) / est["b"]
        g = b["G"] - b["G"][0]
        ax.plot(t, yaw, color=INK, lw=1.2, label="HTC yaw")
        ax.plot(t, enc - enc[0], color=BLUE, lw=1.6, label="encoders, calibrated")
        ax.plot(t, g, color=ORANGE, lw=1.4, label="gyro integral, raw")
        ax.plot(t, (g - est["bias_gyro"] * t) / est["k_gyro"], color=AQUA, lw=1.4, ls="--",
                label="gyro integral, bias and scale corrected")
        style(ax, f"{b['role']}: {b['name']}", "time [s]", "heading change [rad]")
        if j == 0:
            ax.legend(fontsize=8.5, frameon=False)
        ax = axs[1, j]
        pm = midpoint(b, est)
        v_h = np.hypot(*np.gradient(pm, b["t"], axis=0).T)
        s_e = C * (est["r_R"] * b["nR"] + est["r_L"] * b["nL"]) / 2
        ax.plot(t, v_h, color=INK, lw=0.7, alpha=0.7, label="HTC midpoint (finite differences)")
        ax.plot(t, np.abs(np.gradient(s_e, b["t"])), color=BLUE, lw=1.6, label="encoders")
        ax.set_ylim(0, 0.6)
        style(ax, "", "time [s]", "speed [m/s]")
        if j == 0:
            ax.legend(fontsize=8.5, frameon=False, loc="upper right")
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    out = str(Path(a.o).with_name(Path(a.o).stem + "_data.png"))
    fig.savefig(out, dpi=140)
    print("saved", out)


if __name__ == "__main__":
    main()
