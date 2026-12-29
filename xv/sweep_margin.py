"""Sensitivity to the spatial extent attributed to a hidden road user.

The Gaussian phantom kernel of the paper (Eq. 11, bandwidth sigma_ph) has, in the lane-graph form used for the
junction study, a hard counterpart: a hidden road user is treated as occupying its stream corridor of half width
(road-user half width + BUF) and the conflict zone is inflated by BUF. For cars the nominal extent is
1.0 + 0.5 = 1.5 m, the value of sigma_ph. This script varies BUF in the 2-D reference (same decision code).

    python -m xv.sweep_margin            -> results/margin_2d.csv, analysis/margin_2d.csv
"""

from __future__ import annotations

import numpy as np
import pandas as pd

from xv import core as C
from xv import eval2d, scene
from xv.scene import EXP

BUFS = [0.0, 0.25, 0.5, 1.0, 1.5, 2.0]
METHODS = ["Ego-only", "CZ-next", "Lane-IG", "X-VAO", "Full-info"]


def main() -> None:
    out = []
    for b in BUFS:
        C.BUF = b
        scene._W.clear()                                   # zones are computed when the world is built
        d = eval2d.run(["V1", "V2", "V3"], ["left"], range(100), METHODS, tag=f"buf{b:g}")
        d["buf"] = b
        out.append(d)
        print(f"BUF={b:g} done", flush=True)
    d = pd.concat(out, ignore_index=True)
    (EXP / "results").mkdir(exist_ok=True)
    d.to_csv(EXP / "results" / "margin_2d.csv", index=False)
    rows = []
    for (b, v), g in list(d.groupby(["buf", "variant"])) + [((b, "all"), g) for b, g in d.groupby("buf")]:
        p = g.pivot_table(index=["variant", "seed"], columns="method", values="cross_time_s")
        den = (p["Ego-only"] - p["Full-info"]).mean()
        r = dict(buf=b, extent_car=1.0 + b, variant=v, N=len(p), ego=p["Ego-only"].mean(), full=p["Full-info"].mean(),
                 collisions=int(g.collision.sum()), coll_xvao=int(g[g.method == "X-VAO"].collision.sum()),
                 coll_full=int(g[g.method == "Full-info"].collision.sum()))
        for m in ("CZ-next", "Lane-IG", "X-VAO"):
            r["rec_" + m] = (p["Ego-only"] - p[m]).mean() / den
            r["saved_" + m] = (p["Ego-only"] - p[m]).mean()
        rows.append(r)
    a = pd.DataFrame(rows)
    a.to_csv(EXP / "analysis" / "margin_2d.csv", index=False)
    pd.set_option("display.width", 220)
    print(a[a.variant == "all"].round(3).to_string(index=False))
    print(a[a.variant != "all"][["buf", "variant", "ego", "full", "rec_Lane-IG", "rec_X-VAO", "collisions"]].round(3).to_string(index=False))


if __name__ == "__main__":
    main()
