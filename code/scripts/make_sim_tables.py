#!/usr/bin/env python3
"""Строки таблиц главы 5 из сводок results/gnss_loss_summary_sim_<tag>.csv и logs/sim_imu_only.txt."""
import csv
import sys

SEQ = ["mixed_a40_v5", "forest_a40_v5", "field_a40_v5", "mixed_a20_v5",
       "mixed_a80_v5", "mixed_a120_v5", "mixed_a40_v3", "mixed_a40_v10"]
ROWS = [("ORB-SLAM3", "orbslam3_mono_inertial_online"), ("VINS-Fusion (VIO)", "vins_mono_imu"),
        ("VINS-Fusion + петли", "vins_mono_imu_loop_online"), ("OpenVINS", "openvins_mono"),
        ("OpenVINS без онл. калибровки", "openvins_nocalib")]


def load(tag):
    with open(f"results/gnss_loss_summary_sim{'_' + tag if tag else ''}.csv") as f:
        return {(r["sequence"], r["method"]): r for r in csv.DictReader(f)}


def num(v, digits=1):
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    if x != x:
        return None
    return f"{x:.{digits}f}".replace(".", "{,}")


def cell(d, seq, method, keys, digits=1, scale=1.0):
    r = d.get((seq, method))
    if r is None:
        return "--"
    vals = [num(float(r[k]) * scale if r[k] not in ("", "nan") else "nan", digits) for k in keys]
    return "--" if any(v is None for v in vals) else " / ".join(vals)


def table(d, keys, rows=ROWS, digits=1, scale=1.0):
    for label, m in rows:
        print(f"            {label} & " + " & ".join(cell(d, s, m, keys, digits, scale) for s in SEQ) + r" \\")


tag = sys.argv[1] if len(sys.argv) > 1 else "xy"
d = load(tag)
print("% 10 / 30 с");  table(d, ["err_10s_m", "err_30s_m"])
print("% 60 с");  table(d, ["err_60s_m"])
print("% 25 / 50 м");  table(d, ["err_25m_m", "err_50m_m"])
print("% доступность 30 с, %");  table(d, ["avail_30s"], digits=0, scale=100)
print("% 30 с");  table(d, ["err_30s_m"])
