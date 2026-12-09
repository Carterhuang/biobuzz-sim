"""Heatmaps and rankings from tools/shot_map.py results.

    <python with matplotlib> tools/plot_shot_map.py [rev andymark gobilda]

Writes docs/img/shot_map_<robot>.png and sim/analysis/best_spots.json, and prints a ranking.

Cycle estimate (rough, for ranking only): a robot collects 4 POLLEN at the red LOADING ZONE, drives to the
spot, fires all 4, and drives back. time = 2 * straight-line distance / (0.7 * measured top speed)
+ 3 s to intake + 1 s to aim + the launcher's firing time (4 x feed period, or 4 x catapult cycle).
Value = expected hits per minute = 4 * realistic hit rate / cycle time * 60. It ignores routing round the
HIVE frame and FLOWERS, which a real path (and the RL study) has to deal with.
"""
import json, math, pathlib, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
A = ROOT / "sim" / "analysis"
IMG = ROOT / "docs" / "img"
META = json.load(open(ROOT / "sim" / "field_meta.json"))
H = META["field_half"]
TOP_SPEED = dict(rev=1.28, andymark=1.09, gobilda=1.40)          # measured in tests/test_sim.py
FIRE_TIME = dict(rev=4 * 0.30, andymark=4 * 1.0, gobilda=4 * 0.25)
LOADING_RED = np.array([-H + 0.28, (0.622 + 1.207) / 2])        # robot centre when collecting at the zone


def cycle_value(key, s):
    d = float(np.hypot(s["x"] - LOADING_RED[0], s["y"] - LOADING_RED[1]))
    t = 2 * d / (0.7 * TOP_SPEED[key]) + 3.0 + 1.0 + FIRE_TIME[key]
    return 60 * 4 * s["realistic"] / t, t


def draw_field(ax):
    ax.add_patch(Rectangle((-H, -H), 2 * H, 2 * H, fill=False, lw=2, ec="#333"))
    for c, x in (("#d33", -0.32385), ("#36c", 0.32385)):           # HIVEs seen from above (cell span +-0.55 m)
        ax.add_patch(Rectangle((x - 0.26, -0.55), 0.52, 1.10, fill=False, lw=1.5, ec=c))
    for f in META["flowers"].values():
        cx, cy = f["top"]["center"][:2]
        ax.add_patch(Circle((cx, cy), 0.10, fill=False, lw=1.2, ec="#2a2"))
    ax.add_patch(Rectangle((-H, 0.622), 0.2795, 0.585, fill=False, lw=1.5, ec="#d33", ls="--"))
    ax.add_patch(Rectangle((H - 0.2795, -1.207), 0.2795, 0.585, fill=False, lw=1.5, ec="#36c", ls="--"))
    ax.set_xlim(-H - 0.05, H + 0.05); ax.set_ylim(-H - 0.05, H + 0.05); ax.set_aspect("equal")
    ax.set_xticks([]); ax.set_yticks([])


def main(keys):
    best = {}
    for key in keys:
        r = json.load(open(A / f"shot_map_{key}.json"))
        g = r["grid"]
        fig, axs = plt.subplots(1, 2, figsize=(12, 6.3))
        best[key] = {}
        for ax, (end, spots) in zip(axs, sorted(r["ends"].items())):
            draw_field(ax)
            for s in spots:
                if not s["fits"]:
                    ax.add_patch(Rectangle((s["x"] - g / 2, s["y"] - g / 2), g, g, fc="#ddd", ec="none"))
                elif s.get("realistic", 0) > 0:
                    ax.add_patch(Rectangle((s["x"] - g / 2, s["y"] - g / 2), g, g, ec="none",
                                           fc=plt.cm.viridis(s["realistic"])))
            mouth_y = 0.55 * (1 if end == "1" else -1) * math.cos(math.radians(30))
            ax.plot([-0.32385], [mouth_y], marker="*", ms=16, color="#d33", mec="k")
            scored = [s for s in spots if s.get("realistic", 0) > 0]
            by_acc = sorted(scored, key=lambda s: (-s["realistic"], -s["nominal"]))
            for s in scored:
                s["per_min"], s["cycle_s"] = cycle_value(key, s)
            by_val = sorted(scored, key=lambda s: -s["per_min"])
            for i, s in enumerate(by_val[:3]):
                ax.annotate(str(i + 1), (s["x"], s["y"]), color="w", ha="center", va="center", fontsize=9,
                            fontweight="bold", bbox=dict(boxstyle="circle,pad=0.15", fc="#c00", ec="w"))
            n90 = sum(s["realistic"] >= 0.9 for s in scored)
            ax.set_title(f"upward CELL at the {'far (+y)' if end == '1' else 'audience (-y)'} end\n"
                         f"{len(scored)} spots score, {n90} at >= 90% (realistic)", fontsize=11)
            best[key][end] = dict(most_accurate=by_acc[:5], best_cycle=by_val[:5], n_scoring=len(scored), n_90=n90)
        sm = plt.cm.ScalarMappable(cmap="viridis", norm=plt.Normalize(0, 1))
        cb = fig.colorbar(sm, ax=axs, shrink=0.8, pad=0.02); cb.set_label("hit rate with parking error")
        fig.suptitle(f"{r['label']}: where a shot stays in the red CELL (★)\n"
                     f"grey = robot doesn't fit; red numbers = best spots for LOADING-ZONE cycles", fontsize=12)
        IMG.mkdir(parents=True, exist_ok=True)
        fig.savefig(IMG / f"shot_map_{key}.png", dpi=110, bbox_inches="tight"); plt.close(fig)
        print(f"\n== {r['label']}")
        for end, b in best[key].items():
            print(f"  CELL end {end:>2}: {b['n_scoring']} scoring spots, {b['n_90']} >= 90%")
            for s in b["most_accurate"][:3]:
                print(f"    accurate ({s['x']:+.2f},{s['y']:+.2f}) dist {s['dist']:.2f} m  "
                      f"realistic {100 * s['realistic']:.0f}%  nominal {100 * s['nominal']:.0f}%")
            for s in b["best_cycle"][:3]:
                print(f"    cycle    ({s['x']:+.2f},{s['y']:+.2f}) dist {s['dist']:.2f} m  "
                      f"realistic {100 * s['realistic']:.0f}%  {s['cycle_s']:.1f} s/cycle  {s['per_min']:.1f} hits/min")
    (A / "best_spots.json").write_text(json.dumps(best, indent=1))


if __name__ == "__main__":
    main(sys.argv[1:] or ["rev", "andymark", "gobilda"])
