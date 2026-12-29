"""Scene drawings in the paper's figure frame: the ego approaches from the bottom and turns to the left.

World (CARLA) -> figure frame is a rotation: X = -y_world, Y = -x_world (y axis pointing up).

    python -m xv.scenefig        -> figures/fig_junction_scene.{pdf,png}
"""

from __future__ import annotations

import json
import math

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Polygon, Rectangle
from scipy.ndimage import binary_closing, binary_dilation, gaussian_filter, zoom

from xr import figures as XF
from xv import figures as F
from xv.scene import OLD, load_js

ROAD_DARK, WALK, BUILD = "#2b2e33", "#e6e4de", "#b7b5ae"
ROAD_LIGHT, WALK_LIGHT = "#e9e8e3", "#f4f3f0"
COL = {"E": "#ff6b6b", "O": "#58a6ff", "P": "#3ddc84", "N": "#c59bff", "Es": "#ff6b6b"}      # on the dark road
TXT = {"E": "#c62828", "O": "#1565c0", "P": "#1b7a3d", "N": "#6a3fb5"}                        # labels on white
_objs = None


def T(xy):
    a = np.asarray(xy, dtype=float)
    return np.stack([-a[..., 1], -a[..., 0]], -1)


def _rgb(h):
    return [int(h[i:i + 2], 16) / 255 for i in (1, 3, 5)]


def scene_base(ax, win, dark: bool = True, buildings: bool = True) -> None:
    """Road surface (OpenDRIVE raster), sidewalks and building footprints; win = (x0, x1, y0, y1) in the figure frame."""
    global _objs
    x0, x1, y0, y1 = win
    d = np.load(OLD / "cache" / "road_raster.npz")
    p = T(d["xy"])
    W, H = int(round(x1 - x0)) + 1, int(round(y1 - y0)) + 1
    ix, iy = np.round(p[:, 0] - x0).astype(int), np.round(p[:, 1] - y0).astype(int)
    ok = (ix >= 0) & (ix < W) & (iy >= 0) & (iy < H)
    drive, walk = np.zeros((H, W), bool), np.zeros((H, W), bool)
    k = d["kind"]
    drive[iy[ok & (k == 0)], ix[ok & (k == 0)]] = True
    walk[iy[ok & (k == 1)], ix[ok & (k == 1)]] = True
    drive = binary_closing(np.pad(drive, 2), iterations=1)[2:-2, 2:-2]
    anyr = binary_closing(np.pad(drive | walk, 2), iterations=1)[2:-2, 2:-2]
    Z = 8
    up = lambda m: gaussian_filter(zoom(m.astype(float), Z, order=1), 2.0) > 0.5                 # noqa: E731
    D, A = up(drive), up(anyr)
    D = binary_dilation(D, iterations=int(0.6 * Z))            # lane edges lie beyond the outermost 1 m sample
    A = binary_dilation(A | D, iterations=int(0.4 * Z))
    img = np.ones(D.shape + (4,))
    img[..., 3] = 0.0
    img[A] = _rgb(WALK if dark else WALK_LIGHT) + [1.0]
    img[D] = _rgb(ROAD_DARK if dark else ROAD_LIGHT) + [1.0]
    ax.imshow(img, extent=(x0 - 0.5, x1 + 0.5, y0 - 0.5, y1 + 0.5), origin="lower", interpolation="bilinear", zorder=1)
    if buildings:
        if _objs is None:
            f = XF.EXP / "map_cache" / "env_objects.json"      # written by export_map.py (needs CARLA)
            _objs = [o for o in (json.loads(f.read_text()) if f.exists() else [])
                     if o["label"] in ("Buildings", "Walls") and o["ez"] >= 1.5]
        for o in _objs:
            c = T(XF._box(o["cx"], o["cy"], o["yaw"], o["ex"], o["ey"]))
            if c[:, 0].max() < x0 - 5 or c[:, 0].min() > x1 + 5 or c[:, 1].max() < y0 - 5 or c[:, 1].min() > y1 + 5:
                continue
            ax.add_patch(Polygon(c, closed=True, fc=BUILD if dark else "#dcdad4", ec="none", zorder=0))
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])


def occluders(ax, js, lw: float = 0.9, tags=None) -> None:
    for o in js["occluders"]:
        if tags is not None and o["tag"] not in tags:
            continue
        hl, hw = XF.EXTENT.get(o["tag"], (2.5, 1.0))
        ax.add_patch(Polygon(T(XF._box(o["x"], o["y"], o["yaw"], hl, hw)), closed=True, fc="#3d3f44", ec="#ffcf33", lw=lw,
                             hatch="//////", zorder=6))


def box(ax, xy, heading, hl, hw, fc, ec, z=8):
    """Vehicle icon at xy (figure frame) with heading vector (figure frame)."""
    h = np.asarray(heading, float)
    h = h / np.linalg.norm(h)
    n = np.array([-h[1], h[0]])
    c = np.array([xy + hl * h + hw * n, xy - hl * h + hw * n, xy - hl * h - hw * n, xy + hl * h - hw * n])
    ax.add_patch(Polygon(c, closed=True, fc=fc, ec=ec, lw=0.5, zorder=z))
    ax.add_patch(Polygon(np.array([xy + hl * h * 0.95 + hw * n * 0.7, xy + hl * h * 0.45 + hw * n * 0.7,
                                   xy + hl * h * 0.45 - hw * n * 0.7, xy + hl * h * 0.95 - hw * n * 0.7]),
                         closed=True, fc="white", ec="none", alpha=0.75, zorder=z + 1))


def uav_icon(ax, xy, r: float = 2.6, col: str = "#ff9a3c", z: int = 12) -> None:
    for a in (45, 135):
        dx, dy = r * math.cos(math.radians(a)), r * math.sin(math.radians(a))
        ax.plot([xy[0] - dx, xy[0] + dx], [xy[1] - dy, xy[1] + dy], color=col, lw=1.1, zorder=z, solid_capstyle="round")
        for sgn in (-1, 1):
            ax.add_patch(Circle((xy[0] + sgn * dx, xy[1] + sgn * dy), 0.42 * r, fc="none", ec=col, lw=0.8, zorder=z))


def fig_junction(variant: str = "V3", paper: bool = False) -> None:
    """paper=True: junction only (panel b of the merged scenario figure), with the reachable tube of the left
    turn and the phantom demand where it meets the hidden streams; the camera model is written separately."""
    from xv.scene import world
    js = load_js(variant)
    rl, rs = js["routes"]["left"], js["routes"]["straight"]
    win = (-93.0, 15.0, -6.0, 102.0)
    fig = plt.figure(figsize=(2.20, 2.20) if paper else (3.45, 2.52))
    ax = fig.add_axes([0.0, 0.0, 1.0, 1.0] if paper else [0.0, 0.0, 0.73, 1.0])
    scene_base(ax, win)
    if True:                                   # reachable tube of the left turn and the phantom demand on it
        pth, ss = T(np.asarray(rl["ego"]["path_xyz"])[:, :2]), np.asarray(rl["ego"]["s"])
        mm = (ss >= 6.0) & (ss <= rl["ego"]["s_exit"] + 6.0)
        q = pth[mm]
        tg = np.gradient(q, axis=0)
        nn = np.stack([-tg[:, 1], tg[:, 0]], 1) / np.linalg.norm(tg, axis=1, keepdims=True)
        ax.add_patch(Polygon(np.vstack([q + 2.3 * nn, (q - 2.3 * nn)[::-1]]), closed=True, fc="#2fb36d", ec="none",
                             alpha=0.55, zorder=6))
        zs = world(variant).routes["left"].zone
        za, zb = min(a for a, _ in zs.values()), max(b for _, b in zs.values())
        zz = (ss[mm] >= za) & (ss[mm] <= zb)
        ax.add_patch(Polygon(np.vstack([q[zz] + 2.3 * nn[zz], (q[zz] - 2.3 * nn[zz])[::-1]]), closed=True, fc="#ff7a00",
                             ec="none", alpha=0.85, zorder=6))
    lab = dict(fontsize=6.0 if paper else 6.4, zorder=20, bbox=dict(fc="white", ec="none", pad=0.5, alpha=0.9))
    # ego paths: left turn (solid) and the straight alternative (dashed)
    for r, ls, lw in ((rs, (0, (3, 2)), 0.9), (rl, "-", 1.7)):
        p, s = T(np.asarray(r["ego"]["path_xyz"])[:, :2]), np.asarray(r["ego"]["s"])
        m = (s >= 6.0) & (s <= r["ego"]["s_exit"] + 6.0)
        ax.plot(p[m, 0], p[m, 1], color="white", lw=lw, ls=ls, zorder=7, solid_capstyle="butt")
        q = p[m]
        ax.annotate("", xy=q[-1], xytext=q[-6], arrowprops=dict(arrowstyle="-|>", color="white", lw=lw, mutation_scale=7), zorder=7)
    p, s = T(np.asarray(rl["ego"]["path_xyz"])[:, :2]), np.asarray(rl["ego"]["s"])
    i0 = int(np.argmin(np.abs(s - 12.0)))
    box(ax, p[i0], p[i0 + 4] - p[i0], 2.25, 0.95, "#2fb36d", "#0b4d2b", z=9)
    ax.text(p[i0, 0] + 5.0, p[i0, 1], "ego", ha="left", va="center", **lab)
    # conflicting streams
    streams = {st["name"]: st for st in rl["streams"]}
    streams["N"] = next(st for st in rs["streams"] if st["name"] == "N")
    up = {"E": 34, "O": 40, "P": 9, "N": 30}
    for n, st in streams.items():
        c = T(np.asarray(st["cells"])[:, :2])
        k = min(len(c) - 1, 78 if st["kind"] == "car" else 22)
        ax.plot(c[2:k, 0], c[2:k, 1], color=COL[n], lw=1.0, ls=(0, (4, 2)), zorder=5)
        ax.annotate("", xy=c[2], xytext=c[9], arrowprops=dict(arrowstyle="-|>", color=COL[n], lw=1.0, mutation_scale=7), zorder=5)
        cp = T(st["cp_xy"])
        if n == "N":
            ax.add_patch(Circle(cp, 2.6, fc="none", ec=COL[n], lw=1.0, zorder=10))
        for f in st["feeders"]:
            fc_ = T(np.asarray(f["cells"])[:, :2])
            ax.plot(fc_[:42, 0], fc_[:42, 1], color=COL[n], lw=0.8, ls=(0, (1, 1.5)), zorder=5)
        i = up[n]
        if st["kind"] == "car":
            box(ax, c[i], c[i - 3] - c[i], 2.25, 0.95, COL[n], "#22252a")
        else:
            ax.add_patch(Circle(c[i], 1.1, fc=COL[n], ec="#22252a", lw=0.5, zorder=9))
    occluders(ax, js)
    occ = {o["tag"]: T((o["x"], o["y"])) for o in js["occluders"]}
    cE, cO, cP, cN = (T(np.asarray(streams[n]["cells"])[:, :2]) for n in "EOPN")
    for txt, xy, c, ha, va in (("E: cross traffic" if not paper else "E", (win[0] + 2.0, cE[60, 1] - 6.5) if not paper else (cE[62, 0], cE[62, 1] - 5.0), TXT["E"], "left" if not paper else "center", "top"),
                               ("O: oncoming" if not paper else "O", (cO[22, 0] + 13.0, cO[22, 1] + 12.0) if not paper else (cO[50, 0] - 5.0, cO[50, 1]), TXT["O"], "left" if not paper else "right", "center"),
                               ("P: pedestrians" if not paper else "P", (cP[21, 0] - 2.0, cP[21, 1]), TXT["P"], "right", "center"),
                               ("N (straight only)" if not paper else "N", (cN[24, 0] - 1.0, cN[24, 1] + 5.5) if not paper else (cN[30, 0], cN[30, 1] + 4.5), TXT["N"], "right" if not paper else "center", "bottom"),
                               ("truck", (occ["truck"][0] + 4.5, occ["truck"][1] + 1.0), F.INK, "left", "center"),
                               ("vans", (occ["van"][0] - 3.0, occ["van"][1] + 5.0), F.INK, "center", "bottom"),
                               ("bus (B, C)", (occ["bus"][0] + 2.0, occ["bus"][1] - 5.0), F.INK, "center", "top"),
                               ("bus", (occ["busN"][0] + 1.0, occ["busN"][1] - 5.0), F.INK, "center", "top")):
        ax.text(xy[0], xy[1], txt, color=c, ha=ha, va=va, **lab)
    # side entries of geometry C
    fE = T(np.asarray(streams["E"]["feeders"][0]["cells"])[:, :2]) if streams["E"]["feeders"] else None
    fO = T(np.asarray(streams["O"]["feeders"][0]["cells"])[:, :2]) if streams["O"]["feeders"] else None
    if fO is not None:
        if not paper:
            ax.text(fO[6, 0] - 11.0, win[3] - 5.0, "side entry (C)", color=TXT["O"], ha="right", va="center", **lab)
    if fE is not None:
        ax.text(fE[24, 0], fE[24, 1] + 4.0, "side entry (C)" if not paper else "side entries (C)", color=F.INK if paper else TXT["E"],
                ha="center", va="bottom", **lab)
    # UAV and footprint over the stretch that decides the left turn
    u = cO[38] + np.array([-3.0, 0.0])
    ax.add_patch(Circle(u, 22.0, fc="none", ec="#ff9a3c", lw=0.9, ls=(0, (4, 2)), zorder=11))
    uav_icon(ax, u)
    ax.text(u[0] - 15.5, u[1] + 3.0, "UAV and\nfootprint" if not paper else "UAV\nfootprint", color="#b85a00", ha="right", va="center", **lab)
    if True:
        ax.annotate("reachable\ntube", xy=(pth[int(np.argmin(np.abs(ss - 34.0)))] + np.array([2.3, 0.0])), xytext=(4.0, 22.0),
                    ha="center", va="center", color="#1c7a48", arrowprops=dict(arrowstyle="-", lw=0.4, color="#1c7a48"), **lab)
        ax.annotate("phantom\ndemand", xy=T(streams["O"]["cp_xy"]) + np.array([1.0, -3.0]), xytext=(-43.0, 9.0),
                    ha="center", va="center", color="#b85a00", arrowprops=dict(arrowstyle="-", lw=0.4, color="#b85a00"), **lab)
    ax.plot([win[0] + 5, win[0] + 25], [win[2] + 5, win[2] + 5], color=F.INK, lw=1.2, zorder=20)
    ax.text(win[0] + 15, win[2] + 6.5, "20 m", ha="center", va="bottom", **lab)
    for sp in ax.spines.values():
        sp.set_linewidth(0.5)
    ax.text(0.015, 0.985, "(b)" if paper else "(a)", transform=ax.transAxes, ha="left", va="top", fontsize=7.0 if paper else 7.5,
            zorder=30, bbox=dict(fc="white", ec="none", pad=0.8, alpha=0.9))
    if paper:
        F.save(fig, "fig_junction_paper")
        fig = plt.figure(figsize=(1.28, 1.18))
    # camera model
    ax1 = fig.add_axes([0.0, 0.0, 1.0, 1.0] if paper else [0.745, 0.06, 0.255, 0.90])
    Hh, half = 50.0, math.radians(48.4 / 2)
    g = Hh * math.tan(half)
    ax1.fill([0, -g, g], [Hh, 0, 0], color="#ff9a3c", alpha=0.18, lw=0)
    ax1.plot([0, -g], [Hh, 0], color="#e07b1a", lw=0.9)
    ax1.plot([0, g], [Hh, 0], color="#e07b1a", lw=0.9)
    ax1.plot([-g - 6, g + 3], [0, 0], color=F.INK, lw=0.8)
    uav_icon(ax1, (0.0, Hh + 2.5), r=3.4, col=F.INK)
    ax1.text(0.0, Hh + 9.5, "nadir camera", fontsize=6.4, ha="center")
    ax1.annotate("", xy=(0, 0.3), xytext=(0, Hh - 1.5), arrowprops=dict(arrowstyle="<->", lw=0.5))
    ax1.text(1.6, 22.0, "50 m", fontsize=6.4)
    ax1.text(13.5, Hh - 10, "FOV\n48.4°", fontsize=6.4, color="#b85a00", ha="center")
    ax1.add_patch(Rectangle((-14.5, 0), 6.0, 26, fc="#3d3f44", ec="#ffcf33", lw=0.7, hatch="//////"))
    ax1.plot([0, -19.0], [Hh, 0.6], color=F.MUTED, lw=0.6, ls="--")
    ax1.plot([-19.0], [0.9], "x", color="#c62828", ms=3.5, mew=0.9)
    ax1.text(-17.0, -5.5, "hidden", fontsize=6.0, ha="center", va="top", color="#c62828")
    ax1.annotate("", xy=(g, -5.0), xytext=(0, -5.0), arrowprops=dict(arrowstyle="<->", lw=0.5))
    ax1.text(g / 2 + 1.0, -7.0, "22 m", fontsize=6.4, ha="center", va="top")
    ax1.text(-g - 5.0, Hh + 9.5, "(c)" if paper else "(b)", fontsize=7.0 if paper else 7.5, ha="left")
    ax1.set_xlim(-g - 6, g + 4)
    ax1.set_ylim(-16, Hh + 15)
    ax1.set_aspect("equal")
    ax1.axis("off")
    F.save(fig, "fig_camera_paper" if paper else "fig_junction_scene")


if __name__ == "__main__":
    fig_junction()
    fig_junction(paper=True)
