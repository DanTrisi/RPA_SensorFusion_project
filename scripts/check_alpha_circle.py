"""Cross-check of the HTC mounting yaw alpha from the circle bag, via the ICR.

In a manoeuvre with a constant wheel-speed ratio q = s_L / s_R the robot turns about a fixed
point (ICR) on the wheel axis, rho = (b/2)(1+q)/(1-q) to the left of the wheel midpoint. The
tracker then satisfies p_raw = c + R d_C with d_C = d - Rz(alpha) [0, rho] (tracker frame), a
linear least-squares problem like the spin fit (where the ICR is the midpoint, d_C = d). So
d - d_C = rho [-sin(alpha), cos(alpha)] gives alpha and rho independently of the straight run.
Uncertainty: moving-block bootstrap (blocks of 20 HTC samples = 2 s), resampling both bags.

    python scripts/check_alpha_circle.py --spin bags/giro_-15_15.bag --circle bags/giro_0_15.bag
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mads_bag import read_bag  # noqa: E402

R_R, R_L, B = 0.08838, 0.08882, 0.8999          # calibrate_odometry.py results
ALPHA_STRAIGHT, ALPHA_STRAIGHT_SD = 6.2035, (7.22 - 5.48) / 3.92   # [deg], from the 95 % CI


def load(path, min_lh=4):
    """HTC samples [x, y, R00, R01, R10, R11] of Htracker_raw, and encoder counts [left, right]."""
    htc, enc = [], []
    for _, topic, d in read_bag(path, {"htc", "driver"}):
        if topic == "htc":
            if d.get("n_lighthouses", 4) < min_lh:
                continue
            pose = d["Htracker_raw"]["pose"]
            R = pose["R"]
            htc.append((pose["position"][0], pose["position"][1], R[0][0], R[0][1], R[1][0], R[1][1]))
        else:
            enc.append((d["encoders"]["left"], d["encoders"]["right"]))
    return np.array(htc), np.array(enc)


def centre_fit(h):
    """Least squares p_raw = c + R d_C; returns d_C."""
    A = np.zeros((2 * len(h), 4))
    A[0::2, 0] = 1
    A[1::2, 1] = 1
    A[0::2, 2:] = h[:, 2:4]
    A[1::2, 2:] = h[:, 4:6]
    return np.linalg.lstsq(A, h[:, :2].reshape(-1), rcond=None)[0][2:]


def estimate(h_spin, h_circle):
    v = centre_fit(h_spin) - centre_fit(h_circle)
    return np.r_[centre_fit(h_spin), np.degrees(np.arctan2(-v[0], v[1])), np.hypot(*v)]


def block_resample(h, rng, block=20):
    n = len(h) // block
    return np.concatenate([h[i * block:(i + 1) * block] for i in rng.integers(0, n, n)])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--spin", required=True)
    ap.add_argument("--circle", required=True)
    ap.add_argument("-B", type=int, default=1000)
    a = ap.parse_args()
    h_spin, _ = load(a.spin)
    h_circle, enc = load(a.circle)
    q = np.ptp(enc[:, 0]) * R_L / (np.ptp(enc[:, 1]) * R_R)
    rho_enc = B / 2 * (1 + q) / (1 - q)
    x0 = estimate(h_spin, h_circle)
    rng = np.random.default_rng(0)
    bs = np.array([estimate(block_resample(h_spin, rng), block_resample(h_circle, rng)) for _ in range(a.B)])
    lo, hi = np.percentile(bs, [2.5, 97.5], axis=0)
    print("s_L/s_R = %.4f -> ICR %.4f m left of the midpoint (encoders, b = %.4f)" % (q, rho_enc, B))
    for i, name in enumerate(["d_x [m]", "d_y [m]", "alpha circle [deg]", "rho HTC [m]"]):
        print("%-20s %.4f  95%% CI [%.4f, %.4f]  sd %.4f" % (name, x0[i], lo[i], hi[i], bs[:, i].std()))
    a_c, s_c = x0[2], bs[:, 2].std()
    w1, w2 = ALPHA_STRAIGHT_SD ** -2, s_c ** -2
    mean, sd = (w1 * ALPHA_STRAIGHT + w2 * a_c) / (w1 + w2), (w1 + w2) ** -0.5
    print("alpha straight %.2f +- %.2f, circle %.2f +- %.2f deg: difference %.1f sigma" % (
        ALPHA_STRAIGHT, ALPHA_STRAIGHT_SD, a_c, s_c, (a_c - ALPHA_STRAIGHT) / np.hypot(ALPHA_STRAIGHT_SD, s_c)))
    print("inverse-variance mean: alpha = %.2f +- %.2f deg = %.4f rad" % (mean, sd, np.radians(mean)))


if __name__ == "__main__":
    main()
