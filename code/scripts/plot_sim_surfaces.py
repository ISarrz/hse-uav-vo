#!/usr/bin/env python3
"""Рисунок для отчёта: кадры бортовой камеры над тремя поверхностями и на разных высотах.

Кадры берутся из записанных полётов (data/sim/<полёт>/mav0/cam0/data), из середины записи.

    scripts/plot_sim_surfaces.py --out ../graphics/sim_surfaces.png
"""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent.parent
PANELS = [
    ("mixed_a40_v5", "поля и деревья, 40 м"), ("forest_a40_v5", "лес, 40 м"), ("field_a40_v5", "луг, 40 м"),
    ("mixed_a20_v5", "поля и деревья, 20 м"), ("mixed_a80_v5", "поля и деревья, 80 м"), ("mixed_a120_v5", "поля и деревья, 120 м"),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--frac", type=float, default=0.45, help="положение кадра в записи, доля длительности")
    args = ap.parse_args()
    fig, axes = plt.subplots(2, 3, figsize=(12, 5.4))
    for ax, (name, title) in zip(axes.ravel(), PANELS):
        frames = sorted((HERE / f"data/sim/{name}/mav0/cam0/data").glob("*.png"))
        img = plt.imread(str(frames[int(len(frames) * args.frac)]))
        ax.imshow(img if img.ndim == 2 else img[..., 0], cmap="gray", vmin=0, vmax=1)
        ax.set_title(title, fontsize=11)
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(args.out, dpi=200)


if __name__ == "__main__":
    main()
