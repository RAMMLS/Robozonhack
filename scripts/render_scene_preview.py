from __future__ import annotations

from pathlib import Path
import math

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import FancyArrowPatch, Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import yaml


OUT = Path("simulation/results/sorter_scene_preview.png")
SCENARIO = Path("simulation/scenarios/pzpn_warehouse.yaml")


LABELS = [
    ("3 receiving conveyors", (-10.0, -4.5, 0.9)),
    ("merge", (-6.8, 2.6, 0.85)),
    ("singulator", (-5.2, 1.0, 0.95)),
    ("DWS / OVH", (-0.6, 1.25, 2.05)),
    ("NBS matrix", (2.5, -0.9, 1.1)),
    ("3D sorter branch", (6.1, 3.3, 0.9)),
    ("outbound conveyor fan", (7.0, -4.2, 0.95)),
    ("totes / mobile containers", (10.5, 3.4, 0.8)),
]


def main() -> None:
    OUT.parent.mkdir(parents=True, exist_ok=True)
    objects = _load_objects()
    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "figure.facecolor": "#f5f6f4",
            "axes.facecolor": "#f5f6f4",
        }
    )

    fig = plt.figure(figsize=(15, 8), dpi=170)
    grid = fig.add_gridspec(1, 2, width_ratios=[1.25, 1.0], wspace=0.08)

    ax = fig.add_subplot(grid[0, 0], projection="3d")
    ax.view_init(elev=28, azim=-58)
    ax.set_box_aspect((28, 16, 4))

    for _, center, size, yaw, color, alpha in objects:
        pts = _corners(center, size, yaw)
        poly = Poly3DCollection(
            _box_faces(pts),
            facecolors=color,
            edgecolors="#2a2d2e",
            linewidths=0.5,
            alpha=alpha,
        )
        ax.add_collection3d(poly)

    for x in [-8, -5, -2, 1, 4, 7]:
        ax.quiver(
            x,
            0,
            0.82,
            1.15,
            0,
            0,
            color="#e7eef2",
            linewidth=2.0,
            arrow_length_ratio=0.22,
        )

    for text, pos in LABELS:
        ax.text(*pos, text, fontsize=8, color="#1d2529", ha="center")

    ax.set_title("Ozon-like sorter simulation preview", fontsize=13, color="#111517", pad=10)
    ax.set_xlim(-14.0, 14.0)
    ax.set_ylim(-7.5, 7.5)
    ax.set_zlim(0, 3.2)
    ax.set_xlabel("X, m")
    ax.set_ylabel("Y, m")
    ax.set_zlabel("Z, m")
    ax.grid(False)
    ax.xaxis.pane.set_alpha(0.0)
    ax.yaxis.pane.set_alpha(0.0)
    ax.zaxis.pane.set_alpha(0.0)

    ax2 = fig.add_subplot(grid[0, 1])
    ax2.set_title("Top-down process layout", fontsize=13, color="#111517", pad=10)
    ax2.set_aspect("equal")
    ax2.set_xlim(-14.0, 14.0)
    ax2.set_ylim(-7.5, 7.5)
    ax2.set_facecolor("#eef0ed")

    for name, center, size, yaw, color, alpha in objects:
        cx, cy, _ = center
        sx, sy, _ = size
        rect = Rectangle(
            (cx - sx / 2, cy - sy / 2),
            sx,
            sy,
            angle=math.degrees(yaw),
            facecolor=color,
            edgecolor="#2a2d2e",
            linewidth=0.8,
            alpha=min(alpha + 0.05, 1.0),
            rotation_point="center",
        )
        ax2.add_patch(rect)
        if name in {"singulator belt center", "DWS scale", "NBS matrix", "3D sorter deck"}:
            ax2.text(cx, cy + 0.75, name.replace(" belt center", ""), fontsize=8, ha="center")

    ax2.add_patch(
        FancyArrowPatch(
            (-12.0, 0),
            (10.0, 0),
            arrowstyle="-|>",
            mutation_scale=18,
            linewidth=2.2,
            color="#f7f9fb",
        )
    )
    for text, xy in [
        ("receiving A/B/C", (-10.0, 4.4)),
        ("merge", (-6.8, 2.4)),
        ("single-file", (-5.2, -1.0)),
        ("barcode + OVH", (-0.6, -1.0)),
        ("100-dir NBS", (2.5, 1.1)),
        ("3D branch", (6.1, 3.7)),
        ("outbound lanes", (7.2, -4.3)),
        ("mobile totes", (11.2, 3.7)),
    ]:
        ax2.text(
            *xy,
            text,
            fontsize=9,
            color="#172026",
            ha="center",
            va="center",
            bbox={"boxstyle": "round,pad=0.25", "fc": "#f5f6f4", "ec": "#ccd1d2", "lw": 0.6},
        )

    ax2.set_xlabel("X, m")
    ax2.set_ylabel("Y, m")
    ax2.grid(color="#d6dbdc", linewidth=0.6)

    fig.text(
        0.5,
        0.035,
        "Multi-conveyor pipeline: 3 receiving lines -> merge -> singulator -> DWS/OVH -> NBS matrix + 3D branch -> outbound lanes -> totes, overflow, manual inspection.",
        ha="center",
        va="center",
        fontsize=9,
        color="#30383d",
    )
    fig.savefig(OUT, bbox_inches="tight")
    print(OUT.resolve())


def _load_objects() -> list[tuple[str, tuple[float, float, float], tuple[float, float, float], float, str, float]]:
    scenario = yaml.safe_load(SCENARIO.read_text(encoding="utf-8"))
    layout = scenario["layout"]
    objects = [_module_to_object(module) for module in layout.get("modules", [])]
    for index, preview_box in enumerate(layout.get("preview_boxes", []), start=1):
        x, y, z, yaw = [float(value) for value in preview_box["pose"]]
        objects.append((f"Ozon box {index}", (x, y, z), (0.55, 0.34, 0.24), yaw, "#ad7b45", 1.0))
        objects.append((f"Ozon tape {index}", (x, y, z + 0.13), (0.58, 0.08, 0.012), yaw, "#0061ff", 1.0))
    return objects


def _module_to_object(module: dict) -> tuple[str, tuple[float, float, float], tuple[float, float, float], float, str, float]:
    x, y, z, yaw = [float(value) for value in module["pose"]]
    sx, sy, sz = [float(value) for value in module["size"]]
    color = _hex(module.get("color", [0.25, 0.25, 0.25, 1.0]))
    alpha = 0.35 if module.get("module_type") == "floor" else float(module.get("color", [0.25, 0.25, 0.25, 1.0])[3])
    return (str(module["module_id"]), (x, y, z), (sx, sy, sz), yaw, color, alpha)


def _hex(color: list[float]) -> str:
    r, g, b = [max(0, min(255, round(float(value) * 255))) for value in color[:3]]
    return f"#{r:02x}{g:02x}{b:02x}"


def _corners(center: tuple[float, float, float], size: tuple[float, float, float], yaw: float) -> np.ndarray:
    cx, cy, cz = center
    sx, sy, sz = size
    local = np.array(
        [
            [-sx / 2, -sy / 2, -sz / 2],
            [sx / 2, -sy / 2, -sz / 2],
            [sx / 2, sy / 2, -sz / 2],
            [-sx / 2, sy / 2, -sz / 2],
            [-sx / 2, -sy / 2, sz / 2],
            [sx / 2, -sy / 2, sz / 2],
            [sx / 2, sy / 2, sz / 2],
            [-sx / 2, sy / 2, sz / 2],
        ]
    )
    c, s = math.cos(yaw), math.sin(yaw)
    rot = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return local @ rot.T + np.array([cx, cy, cz])


def _box_faces(pts: np.ndarray) -> list[list[np.ndarray]]:
    return [
        [pts[i] for i in [0, 1, 2, 3]],
        [pts[i] for i in [4, 5, 6, 7]],
        [pts[i] for i in [0, 1, 5, 4]],
        [pts[i] for i in [2, 3, 7, 6]],
        [pts[i] for i in [1, 2, 6, 5]],
        [pts[i] for i in [0, 3, 7, 4]],
    ]


if __name__ == "__main__":
    main()
