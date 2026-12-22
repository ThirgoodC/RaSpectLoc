#!/usr/bin/env python3
"""ATE and RPE (Sturm et al., 2012) of a 2-D trajectory against ground truth.

Both files: "t x y z qx qy qz qw" per line. ATE: rigid alignment without scale, then position residuals (as in
the paper); the error without alignment (map frame) is reported too, since the filter works in the map frame.
RPE: relative motion between consecutive estimated poses.
"""
import json
import sys

import numpy as np


def load(path):
    data = np.loadtxt(path, ndmin=2)
    yaw = np.arctan2(2 * (data[:, 7] * data[:, 6] + data[:, 4] * data[:, 5]),
                     1 - 2 * (data[:, 5] ** 2 + data[:, 6] ** 2))
    return data[:, 0], data[:, 1:3], yaw


def stats(err):
    return {"rmse": float(np.sqrt(np.mean(err ** 2))), "mean": float(err.mean()), "median": float(np.median(err)),
            "sd": float(err.std()), "min": float(err.min()), "max": float(err.max())}


def align(src, dst):
    """Rotation and translation that best map src onto dst (least squares)."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    u, _, vt = np.linalg.svd((dst - mu_d).T @ (src - mu_s))
    rot = u @ np.diag([1, np.sign(np.linalg.det(u @ vt))]) @ vt
    return rot, mu_d - rot @ mu_s


def relative(xy, yaw):
    d = np.diff(xy, axis=0)
    c, s = np.cos(yaw[:-1]), np.sin(yaw[:-1])
    return np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], 1), np.diff(yaw)


def evaluate(est_file, gt_file):
    t_e, p_e, y_e = load(est_file)
    t_g, p_g, y_g = load(gt_file)
    ok = (t_e >= t_g[0] - 0.02) & (t_e <= t_g[-1] + 0.02)
    t_e, p_e, y_e = t_e[ok], p_e[ok], y_e[ok]
    y_g = np.unwrap(y_g)
    gt_p = np.stack([np.interp(t_e, t_g, p_g[:, k]) for k in range(2)], 1)
    gt_y = np.interp(t_e, t_g, y_g)
    rot, trans = align(p_e, gt_p)
    ate = np.linalg.norm(p_e @ rot.T + trans - gt_p, axis=1)
    raw = np.linalg.norm(p_e - gt_p, axis=1)
    d_e, a_e = relative(p_e, y_e)
    d_g, a_g = relative(gt_p, gt_y)
    da = np.degrees(np.abs((a_e - a_g + np.pi) % (2 * np.pi) - np.pi))
    c, s = np.cos(a_g), np.sin(a_g)
    diff = d_e - d_g
    rpe_t = np.linalg.norm(np.stack([c * diff[:, 0] + s * diff[:, 1], -s * diff[:, 0] + c * diff[:, 1]], 1), axis=1)
    return {"poses": int(len(t_e)), "ate": stats(ate), "map_frame": stats(raw), "rpe_m": stats(rpe_t),
            "rpe_deg": stats(da)}


if __name__ == "__main__":
    print(json.dumps(evaluate(sys.argv[1], sys.argv[2]), indent=1))
