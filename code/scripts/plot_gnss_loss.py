#!/usr/bin/env python3
"""Рисунок для отчёта: ошибка положения после потери GNSS на нескольких последовательностях.

Читает results/<SEQ>/gnss_loss_curves.csv (создаёт evaluate.py --gnss-loss).

    scripts/plot_gnss_loss.py --out ../graphics/euroc_gnss_loss.png MH_01_easy ...
"""
import argparse
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent.parent
# палитра проверена на различимость при дальтонизме; стиль линии -- второй признак
METHODS = {
    "orbslam3_mono_inertial_online": ("ORB-SLAM3", "#E69F00", "-"),
    "vins_mono_imu_loop_online": ("VINS-Fusion + петли", "#B2182B", "--"),
    "vins_mono_imu": ("VINS-Fusion (VIO)", "#009E73", "-."),
    "openvins_mono": ("OpenVINS", "#0072B2", ":"),
    "openvins_nocalib": ("OpenVINS без онлайн-калибровки", "#56B4E9", "-"),
}
MIN_SAMPLES = 60  # отбрасываем горизонты, достигнутые лишь из нескольких t0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sequences", nargs="+")
    ap.add_argument("--out", required=True)
    ap.add_argument("--axis", choices=["time", "dist"], default="time")
    ap.add_argument("--max", type=float, default=60)
    ap.add_argument("--titles", nargs="+", help="подписи панелей вместо имён последовательностей")
    ap.add_argument("--unit", choices=["cm", "m"], default="cm")
    ap.add_argument("--tag", default="", help="вариант метрики: читать gnss_loss_curves_<tag>.csv")
    ap.add_argument("--band", action="store_true", help="закрасить область между медианой и 90-м перцентилем")
    ap.add_argument("--ymax", type=float, help="общий верхний предел оси ошибки (значения выше обрезаются)")
    ap.add_argument("--skip", nargs="*", default=[], help="методы, которые не рисовать")
    args = ap.parse_args()
    tag = f"_{args.tag}" if args.tag else ""

    n = len(args.sequences)
    cols = 3
    rows = (n + 1 + cols - 1) // cols
    fig, axes = plt.subplots(rows, cols, figsize=(4.2 * cols, 3.2 * rows))
    axes = axes.ravel()
    titles = args.titles or args.sequences
    scale = 100 if args.unit == "cm" else 1
    for ax, seq, title in zip(axes, args.sequences, titles):
        curves = defaultdict(list)
        with open(HERE / f"results/{seq}/gnss_loss_curves{tag}.csv") as f:
            for r in csv.DictReader(f):
                h = float(r["horizon"])
                if r["axis"] == args.axis and h <= args.max and int(r["n"]) >= MIN_SAMPLES:
                    curves[r["method"]].append((h, float(r["median_m"]) * scale, float(r["p90_m"]) * scale))
        for method, (label, color, ls) in METHODS.items():
            pts = curves.get(method)
            if pts and method not in args.skip:
                x, med, p90 = zip(*pts)
                ax.plot(x, med, color=color, ls=ls, lw=1.6)
                if args.band:
                    ax.fill_between(x, med, p90, color=color, alpha=0.12, lw=0)
        ax.set_title(title, fontsize=10)
        ax.set_xlim(0, args.max)
        ax.set_ylim(0, args.ymax)
        ax.grid(alpha=0.25, lw=0.5)
        ax.tick_params(labelsize=7)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        ax.set_xlabel("время после потери GNSS, с" if args.axis == "time" else "путь после потери GNSS, м", fontsize=8)
        ax.set_ylabel("ошибка положения, " + ("см" if args.unit == "cm" else "м"), fontsize=8)

    leg = axes[n]
    leg.axis("off")
    for method, (label, color, ls) in METHODS.items():
        if method not in args.skip:
            leg.plot([], [], color=color, ls=ls, lw=1.6, label=label)
    leg.legend(loc="center", fontsize=10, frameon=False, handlelength=3)
    for ax in axes[n + 1:]:
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(args.out, dpi=200)


if __name__ == "__main__":
    main()
