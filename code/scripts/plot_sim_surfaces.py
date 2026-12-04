#!/usr/bin/env python3
"""Рисунок для отчёта: участки трёх поверхностей размером с кадр камеры на высоте 40 м.

    scripts/plot_sim_surfaces.py --out ../graphics/sim_surfaces.png
"""
import argparse
import math
from pathlib import Path


import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent.parent
GROUND, HFOV, ASPECT = 600.0, 1.375, 480 / 752
NAMES = {"mixed": "поля и деревья", "forest": "лес", "field": "луг"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--alt", type=float, default=40.0)
    args = ap.parse_args()
    fig, axes = plt.subplots(1, 3, figsize=(12, 2.8))
    for ax, (name, title) in zip(axes, NAMES.items()):
        img = plt.imread(str(HERE / f"sim/generated/textures/{name}.png"))
        img = img if img.ndim == 2 else img[..., 0]
        px_per_m = img.shape[1] / GROUND
        w = int(2 * args.alt * math.tan(HFOV / 2) * px_per_m)
        h = int(w * ASPECT)
        c = img.shape[0] // 2
        crop = img[c - h // 2:c + h // 2, c - w // 2:c + w // 2]
        ax.imshow(crop, cmap="gray", vmin=0, vmax=1 if img.max() <= 1 else 255)
        ax.set_title(title, fontsize=11)
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(args.out, dpi=200)


if __name__ == "__main__":
    main()
