#!/usr/bin/env python3
"""Trajectory and HASTE-initialization statistics for one x_evaluate output folder.

Trajectory metric reproduces x_evaluate (jpl-x/x_evaluate, src/x_evaluate/trajectory_evaluation.py,
evaluate_trajectory() and get_relative_errors_wrt_traveled_dist()), as used for Table II of
Mahlknecht et al., "Exploring Event Camera-based Odometry for Planetary Robots", RA-L 7(4), 2022:
  * estimates with t == -1 or NaNs are dropped, estimates and ground truth are associated by nearest timestamp
    (max. 10 ms difference),
  * 4-DoF (position + yaw) Umeyama alignment on the ground-truth time range [t0 + 3 s, t0 + 8 s]
    (rpg_align(..., AlignmentType.PosYaw, use_subtrajectory=True); the 4-DoF alignment recommended for VIO by
    Zhang & Scaramuzza, "A Tutorial on Quantitative Trajectory Evaluation for Visual(-Inertial) Odometry", IROS 2018),
  * MPE = mean absolute position error / ground-truth trajectory length * 100 [%].
Simplification: association uses, for every estimate, the nearest ground-truth sample (evo associates both ways).
Only the last estimate per timestamp is kept.

Usage: eval_traj.py OUTPUT_FOLDER [--label NAME]
"""
import argparse
import os
import numpy as np


def read_csv(path):
    return np.genfromtxt(path, delimiter=';', names=True, dtype=None, encoding=None)


def best_yaw(C):
    # rpg_trajectory_evaluation.py get_best_yaw(): maximise trace(Rz(theta) * C)
    A = C[0, 1] - C[1, 0]
    B = C[0, 0] + C[1, 1]
    return np.pi / 2 - np.arctan2(B, A)


def rot_z(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def align_posyaw(gt, est):
    mu_m, mu_d = gt.mean(0), est.mean(0)
    m0, d0 = gt - mu_m, est - mu_d
    R = rot_z(best_yaw(d0.T @ m0))
    t = mu_m - R @ mu_d
    return R, t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('folder')
    ap.add_argument('--label', default=None)
    a = ap.parse_args()

    pose = read_csv(os.path.join(a.folder, 'pose.csv'))
    gt = read_csv(os.path.join(a.folder, 'gt.csv'))

    t_est = pose['t'].astype(float)
    p_est = np.stack([pose['estimated_p_x'], pose['estimated_p_y'], pose['estimated_p_z']], 1).astype(float)
    ok = (t_est != -1) & np.all(np.isfinite(p_est), 1)
    t_est, p_est = t_est[ok], p_est[ok]
    # keep last estimate per timestamp
    _, idx = np.unique(t_est[::-1], return_index=True)
    idx = len(t_est) - 1 - idx
    t_est, p_est = t_est[idx], p_est[idx]

    t_gt = gt['t'].astype(float)
    p_gt = np.stack([gt['p_x'], gt['p_y'], gt['p_z']], 1).astype(float)
    order = np.argsort(t_gt)
    t_gt, p_gt = t_gt[order], p_gt[order]

    j = np.clip(np.searchsorted(t_gt, t_est), 1, len(t_gt) - 1)
    j = np.where(np.abs(t_gt[j - 1] - t_est) < np.abs(t_gt[j] - t_est), j - 1, j)
    valid = np.abs(t_gt[j] - t_est) <= 0.01
    t_s, est_s, gt_s = t_est[valid], p_est[valid], p_gt[j[valid]]

    sub = (t_s >= t_gt[0] + 3) & (t_s <= t_gt[0] + 8)
    if sub.sum() < 3:
        sub = np.ones_like(t_s, dtype=bool)
    R, t = align_posyaw(gt_s[sub], est_s[sub])
    est_al = est_s @ R.T + t

    err = np.linalg.norm(est_al - gt_s, axis=1)
    gt_len = np.sum(np.linalg.norm(np.diff(p_gt, axis=0), axis=1))
    duration_gt = t_gt[-1] - t_gt[0]
    covered = (t_s[-1] - t_s[0]) / duration_gt * 100 if len(t_s) else 0

    label = a.label or os.path.basename(os.path.normpath(a.folder))
    print(f"{label}: MPE {np.mean(err) / gt_len * 100:.2f} % | ATE-RMSE {np.sqrt(np.mean(err ** 2)):.3f} m | "
          f"final err {err[-1]:.3f} m | GT length {gt_len:.1f} m | estimates {len(t_s)} | "
          f"time covered {covered:.0f} %")

    fe = os.path.join(a.folder, 'haste_feature_events.csv')
    if os.path.exists(fe) and os.path.getsize(fe) > 100:
        d = read_csv(fe)
        typ = d['type']
        n = {k: int(np.sum(typ == k)) for k in ['seed', 'init', 'timeout', 'lost']}
        lat = d['dt'][typ == 'init'].astype(float) * 1e3
        life = d['dt'][typ == 'lost'].astype(float) * 1e3
        s = f"    features: seeds {n['seed']}, HASTE inits {n['init']}, timeouts {n['timeout']}, lost {n['lost']}"
        if len(lat):
            s += f" | seed->init latency [ms] median {np.median(lat):.1f}, p90 {np.percentile(lat, 90):.1f}"
        if len(life):
            s += f" | track life after init [ms] median {np.median(life):.0f}"
        print(s, flush=True)
    dc = os.path.join(a.folder, 'haste_detections.csv')
    if os.path.exists(dc) and os.path.getsize(dc) > 80:
        d = np.atleast_1d(read_csv(dc))
        print(f"    detections {len(d)}: requested {int(d['n_requested'].sum())}, detected {int(d['n_detected'].sum())},"
              f" window events median {int(np.median(d['n_window_events']))},"
              f" detector wall time median {np.median(d['wall_time_ms']):.2f} ms")


if __name__ == '__main__':
    main()
