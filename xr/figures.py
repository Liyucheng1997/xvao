"""Plot style and scene-drawing helpers shared by the figure scripts in ``xv``.

Importing this module sets the matplotlib style (IEEE column width, serif 8 pt, vector PDF).
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
EXP = ROOT / "experiments" / "r1_crossroad"
FIG = EXP / "figures"
COL1, COL2 = 3.5, 7.16          # IEEE column / page width [in]

plt.rcParams.update({
    "font.family": "serif", "font.serif": ["Times New Roman", "Nimbus Roman", "DejaVu Serif"],
    "mathtext.fontset": "stix", "font.size": 8, "axes.titlesize": 8, "axes.labelsize": 8,
    "legend.fontsize": 6.5, "xtick.labelsize": 7, "ytick.labelsize": 7, "figure.dpi": 150,
    "savefig.dpi": 300, "savefig.bbox": "tight", "savefig.pad_inches": 0.02, "axes.grid": True,
    "grid.alpha": 0.25, "axes.linewidth": 0.6, "lines.linewidth": 1.0, "pdf.fonttype": 42,
})


EXTENT = {"truck": (2.6, 1.3), "bus": (5.6, 1.45), "van": (2.95, 1.0), "van2": (2.35, 0.95)}
STREAM_COL = {"E": "#d62728", "O": "#1f77b4", "P": "#2ca02c"}


def _box(x, y, yaw_deg, hl, hw):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return [(x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))]


def draw_scene(ax, sc: dict, R: float = 62.0, cx=None, cy=None, labels=True, lw=1.2):
    j = sc["ego"]["junction"]
    cx = j["cx"] - 4.0 if cx is None else cx
    cy = j["cy"] + 8.0 if cy is None else cy
    f = EXP / "map_cache" / "env_objects.json"       # building footprints; written by export_map.py (needs CARLA)
    objs = json.loads(f.read_text()) if f.exists() else []
    for o in objs:
        if o["label"] not in ("Buildings", "Walls") or o["ez"] < 1.5:
            continue
        if abs(o["cx"] - cx) > R + 25 or abs(o["cy"] - cy) > R + 25:
            continue
        ax.add_patch(Polygon(_box(o["cx"], o["cy"], o["yaw"], o["ex"], o["ey"]), closed=True,
                             fc=(0.55, 0.55, 0.6, 0.22), ec="none", zorder=0))
    path = np.asarray(sc["ego"]["path_xyz"])
    s = np.asarray(sc["ego"]["s"])
    m = (s >= -2) & (s <= sc["ego"]["s_exit"])
    ax.plot(path[m, 0], path[m, 1], "k-", lw=lw + 0.4, zorder=3)
    ax.annotate("", xy=path[m][12, :2], xytext=path[m][0, :2], arrowprops=dict(arrowstyle="->", color="k", lw=0.9))
    if labels:
        ax.text(path[m][0, 0] - 2, path[m][0, 1] - 3.0, "ego", fontsize=7, ha="center")
    for st in sc["streams"]:
        cells = np.asarray(st["cells"])
        k = 70 if st["kind"] == "car" else 40
        ax.plot(cells[:k, 0], cells[:k, 1], "-", color=STREAM_COL[st["name"]], lw=lw, zorder=2)
        ax.annotate("", xy=cells[3, :2], xytext=cells[12, :2],
                    arrowprops=dict(arrowstyle="->", color=STREAM_COL[st["name"]], lw=0.9))
        ax.plot(*st["cp_xy"], "o", color=STREAM_COL[st["name"]], ms=4, mec="k", mew=0.4, zorder=4)
        for f in st["feeders"]:
            fc = np.asarray(f["cells"])
            ax.plot(fc[:45, 0], fc[:45, 1], "--", color=STREAM_COL[st["name"]], lw=0.9, zorder=2)
    for o in sc["occluders"]:
        hl, hw = EXTENT.get(o["tag"], (2.5, 1.0))
        ax.add_patch(Polygon(_box(o["x"], o["y"], o["yaw"], hl, hw), closed=True, fc="#ffc000", ec="k", lw=0.4,
                             zorder=3))
    ax.set_xlim(cx - R, cx + R)
    ax.set_ylim(cy + R, cy - R)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
