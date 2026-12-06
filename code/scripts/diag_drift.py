#!/usr/bin/env python3
"""Разбор ошибки итоговых траекторий: масштаб (совмещение Sim(3)) и дрейф курса.

Запуск: diag_drift.py <папка с данными> <полёт> ...; читает results/<полёт>/runs/*.tum.
Для каждого запуска печатает ATE при совмещении SE(3) и Sim(3), оценённый масштаб,
дрейф курса (95-й перцентиль модуля и значение в конце полёта) и ошибку в первой
и последней трети полёта. Запуски с ATE больше 20 м (расхождение) пропускаются.
"""
import glob
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation as Rot


def umeyama(x, y, with_scale):
    mx, my = x.mean(0), y.mean(0)
    xc, yc = x - mx, y - my
    u, d, vt = np.linalg.svd(yc.T @ xc / len(x))
    s = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        s[2, 2] = -1
    r = u @ s @ vt
    c = (d * np.diag(s)).sum() / (xc ** 2).sum(1).mean() if with_scale else 1.0
    return c, r, my - c * r @ mx


def main():
    root = sys.argv[1]
    print("seq,file,ate_se3_m,ate_sim3_m,scale,yaw_drift_p95_deg,yaw_drift_end_deg,err_first_third_m,err_last_third_m")
    for seq in sys.argv[2:]:
        g = np.loadtxt(f"{root}/{seq}/mav0/state_groundtruth_estimate0/data.csv",
                       delimiter=",", skiprows=1, usecols=range(8))
        tg, pg, qg = g[:, 0] * 1e-9, g[:, 1:4], g[:, [5, 6, 7, 4]]
        for f in sorted(glob.glob(f"results/{seq}/runs/*.tum")):
            b = os.path.basename(f)
            if "loop" in b or "online" in b or os.path.getsize(f) == 0:
                continue
            a = np.loadtxt(f)
            te = a[:, 0]
            idx = np.searchsorted(tg, te).clip(1, len(tg) - 1)
            idx -= (te - tg[idx - 1]) < (tg[idx] - te)
            ok = np.abs(tg[idx] - te) < 0.01
            pe, qe, pr, qr = a[ok, 1:4], a[ok, 4:8], pg[idx[ok]], qg[idx[ok]]
            _, r, t = umeyama(pe, pr, False)
            e = np.linalg.norm(pr - ((r @ pe.T).T + t), axis=1)
            ate = np.sqrt((e ** 2).mean())
            if ate > 20:
                continue
            c, r2, t2 = umeyama(pe, pr, True)
            ate_s = np.sqrt((np.linalg.norm(pr - (c * (r2 @ pe.T).T + t2), axis=1) ** 2).mean())
            # поворот между СК оценки и эталона по ориентациям; его изменение за полёт -- дрейф курса
            d = Rot.from_quat(qr) * Rot.from_quat(qe).inv()
            rel = (d * d[:200].mean().inv()).as_euler("zyx", degrees=True)[:, 0]
            n = len(e) // 3
            print(f"{seq},{b},{ate:.2f},{ate_s:.2f},{c:.3f},{np.percentile(np.abs(rel), 95):.1f},"
                  f"{rel[-200:].mean():.1f},{e[:n].mean():.2f},{e[-n:].mean():.2f}")


if __name__ == "__main__":
    main()
