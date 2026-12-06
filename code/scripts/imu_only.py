#!/usr/bin/env python3
"""Базовый уровень: счисление пути только по IMU после потери GNSS.

Для моментов отказа t0 (та же сетка, что в evaluate.py --gnss-loss) положение,
скорость и ориентация в момент t0 берутся из эталона (до отказа их знает автопилот),
постоянные смещения датчиков оцениваются по окну [t0 - W, t0] сравнением показаний
IMU с эталоном. Дальше показания IMU интегрируются без коррекций. Выводится медиана
по t0 ошибки положения через 10/30/60 с.

    scripts/imu_only.py mixed_a40_v5 --dataset sim [--horizontal]
"""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot

HERE = Path(__file__).resolve().parent.parent
HORIZONS_S = (10, 30, 60)


def load(seq_dir):
    imu = np.loadtxt(seq_dir / "mav0/imu0/data.csv", delimiter=",", skiprows=1)
    gt = np.loadtxt(seq_dir / "mav0/state_groundtruth_estimate0/data.csv", delimiter=",", skiprows=1, usecols=range(11))
    return imu[:, 0] * 1e-9, imu[:, 1:4], imu[:, 4:7], gt[:, 0] * 1e-9, gt[:, 1:4], Rot.from_quat(gt[:, [5, 6, 7, 4]]), gt[:, 8:11]


def window_biases(ti, gyro, acc, tg, q, v, t_a, t_b, gravity):
    """Смещения гироскопа и акселерометра: среднее (показание - истинное значение) в окне."""
    k = 10
    m = np.where((tg >= t_a) & (tg <= t_b))[0]
    m = m[(m + k < len(tg))]
    dt = (tg[m + k] - tg[m])[:, None]
    w_true = (q[m].inv() * q[m + k]).as_rotvec() / dt
    a_true = (v[m + k] - v[m]) / dt
    tm = (tg[m + k] + tg[m]) / 2
    q_mid = q[m + k // 2]
    f_true = q_mid.inv().apply(a_true - gravity)
    w_meas = np.stack([np.interp(tm, ti, gyro[:, i]) for i in range(3)], axis=1)
    f_meas = np.stack([np.interp(tm, ti, acc[:, i]) for i in range(3)], axis=1)
    return (w_meas - w_true).mean(axis=0), (f_meas - f_true).mean(axis=0)


def integrate(ti, gyro, acc, t0, horizon, R0, p0, v0, bg, ba, gravity):
    i = np.searchsorted(ti, t0)
    j = np.searchsorted(ti, t0 + horizon)
    R, p, v = R0, p0.copy(), v0.copy()
    out_t, out_p = [], []
    for k in range(i, j - 1):
        dt = ti[k + 1] - ti[k]
        a = R.apply(acc[k] - ba) + gravity
        p = p + v * dt + 0.5 * a * dt * dt
        v = v + a * dt
        R = R * Rot.from_rotvec((gyro[k] - bg) * dt)
        out_t.append(ti[k + 1])
        out_p.append(p)
    return np.array(out_t), np.array(out_p)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sequences", nargs="+")
    ap.add_argument("--dataset", default="euroc")
    ap.add_argument("--window", type=float, default=10.0)
    ap.add_argument("--t0-step", type=float, default=5.0)
    ap.add_argument("--gravity", type=float, default=9.8)
    ap.add_argument("--horizontal", action="store_true")
    args = ap.parse_args()
    g = np.array([0.0, 0.0, -args.gravity])

    rows = []
    for seq in args.sequences:
        ti, gyro, acc, tg, p, q, v = load(HERE / f"data/{args.dataset}/{seq}")
        errs = {h: [] for h in HORIZONS_S}
        for t0 in np.arange(max(tg[0], ti[0]) + args.window, min(tg[-1], ti[-1]) - min(HORIZONS_S), args.t0_step):
            i0 = np.searchsorted(tg, t0)
            bg, ba = window_biases(ti, gyro, acc, tg, q, v, t0 - args.window, t0, g)
            horizon = min(max(HORIZONS_S), tg[-1] - t0 - 0.1)
            t, pp = integrate(ti, gyro, acc, tg[i0], horizon, q[i0], p[i0], v[i0], bg, ba, g)
            for h in HORIZONS_S:
                if h <= horizon:
                    k = np.searchsorted(t, tg[i0] + h) - 1
                    d = pp[k] - np.array([np.interp(t[k], tg, p[:, a]) for a in range(3)])
                    errs[h].append(np.linalg.norm(d[:2] if args.horizontal else d))
        row = {"sequence": seq, "method": "imu_only"}
        for h in HORIZONS_S:
            row[f"err_{h}s_m"] = float(np.median(errs[h])) if errs[h] else float("nan")
            row[f"n_{h}s"] = len(errs[h])
        rows.append(row)
        print(f"{seq:18s} imu_only  " + " ".join(f"{row[f'err_{h}s_m']:7.2f}" for h in HORIZONS_S))

    out = HERE / f"results/imu_only_{args.dataset}{'_xy' if args.horizontal else ''}.csv"
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    main()
