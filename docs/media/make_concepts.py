"""Draw the README's key-concept figure from real runs of our code.

    python docs/media/make_concepts.py [out_dir]

(a) Theorem 4 and Lemma 5: a disconnected G(0) and the sqrt(5)/r_comm cells.
(b) Strategy 2 on three levels, each match colored by the level that made it.
(c) Strategy 4: the relay legs of one rendezvous round.
(d) D_n / D*_n of Strategies 2-5 at r_comm = 0.09 (the slow part, under a minute).

It writes the same panels twice: concepts.png in a 2 x 2 grid for wide screens, and
concepts-narrow.png in one column for phones, where the grid's text would shrink to about 5 px.
The README picks one with a <picture> element and a max-width media query.
The output is deterministic: fixed seeds and exact assignments.
"""

from __future__ import annotations

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "src"))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch, Patch, Rectangle  # noqa: E402

from robotic_networks import bounds, components, random_instance, solve  # noqa: E402
from robotic_networks.grid import cell_bounds, row_col  # noqa: E402

DPI = 200
# (file, columns, width in inches)
LAYOUTS = (("concepts.png", 2, 9.0), ("concepts-narrow.png", 1, 4.4))

# the instances (the README caption cites them)
A = dict(n=40, seed=11, r_comm=0.2, eps=0.01)
B = dict(n=150, seed=0, levels=[1, 2, 4])
C = dict(n=60, seed=261, r_comm=0.09)
D = dict(r_comm=0.09, ns=[100, 200, 500, 1000, 2000, 5000], seeds=range(5))

# colorblind-safe categorical slots (validated all-pairs), ink and chrome
BLUE, ORANGE, AQUA = "#2a78d6", "#eb6834", "#1baf7a"
INK, INK2 = "#1b1b1a", "#52514e"
GRID, RULE, FAINT, SHADE, SHADE2 = "#e4e3dd", "#c3c2b7", "#d3d1c9", "#ebe9e2", "#d4d2c8"
RC = r"$r_\mathrm{comm}$"

plt.rcParams.update({
    "font.family": "DejaVu Sans", "mathtext.fontset": "dejavusans", "font.size": 10, "text.color": INK,
    "axes.edgecolor": RULE, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
    "figure.facecolor": "white", "savefig.facecolor": "white",
})

# layout in inches: square map panels, a heading above and a legend below each
GAP, HEAD, LEG, ROWGAP, MT = 0.5, 0.78, 0.64, 0.2, 0.12
PW = (9.0 - 0.3 - 0.3 - GAP) / 2  # panel side: the 9 in 2 x 2 sheet less its margins and gap
ROW = HEAD + PW + LEG + ROWGAP


class Sheet:
    """A figure `W` inches wide with panels 0-3 in `cols` centered columns."""

    def __init__(self, cols, W):
        self.cols, self.W = cols, W
        self.margin = (W - cols * PW - (cols - 1) * GAP) / 2
        rows = math.ceil(4 / cols)
        # panels 0-2 have a legend below; panel 3 keeps its legend inside the plot
        self.H = MT + rows * ROW - ROWGAP - (LEG if 2 // cols < rows - 1 else 0)
        self.fig = plt.figure(figsize=(self.W, self.H), dpi=DPI)

    def box(self, i):
        """(left, bottom) of panel i's square, in inches."""
        row, col = divmod(i, self.cols)
        return self.margin + col * (PW + GAP), self.H - MT - HEAD - PW - row * ROW

    def axes(self, i, pad_l=0.0, pad_b=0.0, pad_t=0.0):
        x, y = self.box(i)
        return self.fig.add_axes([(x + pad_l) / self.W, (y + pad_b) / self.H, (PW - pad_l) / self.W,
                                  (PW - pad_b - pad_t) / self.H])

    def map_axes(self, i):
        ax = self.axes(i)
        ax.set_xlim(-0.004, 1.004)
        ax.set_ylim(-0.004, 1.004)
        ax.set_aspect("equal")
        ax.axis("off")
        return ax

    def heading(self, i, title, sub):
        x, y = self.box(i)
        top = y + PW + HEAD
        self.fig.text(x / self.W, (top - 0.06) / self.H, title, fontsize=12, weight="bold", va="top")
        self.fig.text(x / self.W, (top - 0.32) / self.H, sub, fontsize=9.5, color=INK2, va="top", linespacing=1.4)

    def legend_below(self, i, handles, ncol):
        x, y = self.box(i)
        self.fig.legend(handles=handles, loc="upper left", bbox_to_anchor=(x / self.W, (y - 0.04) / self.H),
                        ncol=ncol, frameon=False, fontsize=9.5, handlelength=1.5, columnspacing=1.0,
                        handletextpad=0.5, borderaxespad=0, borderpad=0, labelspacing=0.35)


def grid_lines(ax, b, color, lw):
    t = np.linspace(0, 1, b + 1)
    segs = [[(v, 0), (v, 1)] for v in t] + [[(0, v), (1, v)] for v in t]
    ax.add_collection(LineCollection(segs, colors=color, linewidths=lw, zorder=1))


def frame(ax):
    ax.add_patch(Rectangle((0, 0), 1, 1, fc="none", ec=INK2, lw=1.2, zorder=8))


def dot(color, label, marker="o", size=6, mec="white"):
    return Line2D([], [], ls="", marker=marker, ms=size, mfc=color, mec=mec, mew=0.8, label=label)


def line(color, label, lw=2.0, ls="-"):
    return Line2D([], [], color=color, lw=lw, ls=ls, label=label)


def panel_a(sheet):
    n, r, eps = A["n"], A["r_comm"], A["eps"]
    pts = random_instance(n, A["seed"]).robots
    lab = components(pts, r)
    sizes = np.bincount(lab)
    assert len(sizes) <= 3, "panel (a) colors at most three components"
    order = np.argsort(-sizes, kind="stable")
    big = int(order[0])
    color = {int(k): c for k, c in zip(order, (BLUE, ORANGE, AQUA))}
    b = math.ceil(math.sqrt(5) / r)
    ax = sheet.map_axes(0)
    rr, cc = row_col(pts, b)
    occupied = sorted(set(zip(rr.tolist(), cc.tolist())))
    for i, j in occupied:
        x0, x1, y0, y1 = cell_bounds(i, j, b)
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=SHADE, lw=0, zorder=0))
    grid_lines(ax, b, GRID, 0.7)
    clip = Rectangle((0, 0), 1, 1, transform=ax.transData)
    for p, k in zip(pts, lab):
        if k != big:  # their ranges hold no robot of the big component
            for disc in (Circle(p, r, fc=color[int(k)], ec="none", alpha=0.06, zorder=2),
                         Circle(p, r, fc="none", ec=color[int(k)], lw=0.8, alpha=0.55, zorder=2)):
                ax.add_patch(disc)
                disc.set_clip_path(clip)
    d = np.hypot(pts[:, None, 0] - pts[None, :, 0], pts[:, None, 1] - pts[None, :, 1])
    i, j = np.nonzero(np.triu(d <= r, 1))
    ax.add_collection(LineCollection(np.stack([pts[i], pts[j]], 1), colors=[color[int(lab[a])] for a in i],
                                     linewidths=1.1, zorder=3))
    ax.scatter(pts[:, 0], pts[:, 1], s=30, c=[color[int(k)] for k in lab], edgecolors="white", linewidths=0.9,
               zorder=4)
    frame(ax)
    need = bounds.lemma5_n(r, eps)
    sheet.heading(0, "(a) Optimality needs a connected G(0)",
                  f"n = {n}, {RC} = {r}: G(0) has {len(sizes)} components. Lemma 5:\n"
                  f"n ≥ {need:,.0f} robots occupy all {b}×{b} cells w.p. ≥ {1 - eps:g}.")
    sheet.legend_below(0, [line(BLUE, f"G(0) edge: distance ≤ {RC}", 1.2),
                           Patch(fc=SHADE, ec=GRID, label=f"occupied cell, side ≤ {RC}/√5"),
                           Line2D([], [], ls="", marker="o", ms=11, mfc="#fbe7df", mec=ORANGE, mew=0.8,
                                  label=f"range {RC}")], 2)


def panel_b(sheet):
    n, levels = B["n"], B["levels"]
    inst = random_instance(n, B["seed"])
    plan = solve(inst, 2, levels=levels)
    lv = plan.meta["level"]
    count = plan.meta["matched_by_level"]
    ax = sheet.map_axes(1)
    for b, lw, col in zip(levels[::-1], (0.7, 1.5, 2.4), (RULE, INK2, INK2)):
        grid_lines(ax, b, col, lw)
    style = {3: (BLUE, 1.0), 2: (AQUA, 1.8), 1: (ORANGE, 2.3)}
    tgt = inst.targets[plan.perm]
    for level in (3, 2, 1):
        m = lv == level
        ax.add_collection(LineCollection(np.stack([inst.robots[m], tgt[m]], 1), colors=style[level][0],
                                         linewidths=style[level][1], capstyle="round", zorder=6 - level))
    ax.scatter(inst.targets[:, 0], inst.targets[:, 1], s=11, marker="s", facecolors="white", edgecolors=INK2,
               linewidths=0.8, zorder=6)
    ax.scatter(inst.robots[:, 0], inst.robots[:, 1], s=11, c=INK, linewidths=0, zorder=7)
    frame(ax)
    sq = [b * b for b in levels]
    sheet.heading(1, "(b) Hierarchy: most matches stay local",
                  f"Strategy 2, n = {n}, levels of {sq[0]}, {sq[1]} and {sq[2]} squares.\n"
                  f"Each square passes what it cannot match up a level.")
    sheet.legend_below(1, [line(BLUE, f"in its cell: {count[2]}", 1.4), line(AQUA, f"in its quarter: {count[1]}"),
                           line(ORANGE, f"in the whole square: {count[0]}", 2.3), dot(INK, "robot", size=5, mec=INK),
                           dot("white", "target", marker="s", size=5, mec=INK2)], 2)


def panel_c(sheet):
    n, r = C["n"], C["r_comm"]
    inst = random_instance(n, C["seed"])
    plan = solve(inst, 4, r_comm=r)
    rr = plan.meta["rounds"][0]
    b, c = plan.meta["b"], rr.center[0]
    unmatched = plan.meta["level"] < 2
    ax = sheet.map_axes(2)
    x0, x1, y0, y1 = cell_bounds(c, 0, b)
    ax.add_patch(Rectangle((0, y0), 1, y1 - y0, fc=SHADE, lw=0, zorder=0))
    x0, x1, y0, y1 = cell_bounds(c, c, b)
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=SHADE2, lw=0, zorder=0))
    grid_lines(ax, b, GRID, 0.7)
    tgt = inst.targets[plan.perm]
    ax.add_collection(LineCollection(np.stack([inst.robots, tgt], 1), colors=FAINT, linewidths=0.8, zorder=1))
    for leg in rr.legs:
        if leg.length > 1e-9:
            ax.add_patch(FancyArrowPatch(leg.start, leg.end, arrowstyle="-|>", mutation_scale=8, lw=1.2,
                                         color=INK, shrinkA=0, shrinkB=0, zorder=4))
    m = ~unmatched
    ax.scatter(inst.robots[m, 0], inst.robots[m, 1], s=16, c=BLUE, edgecolors="white", linewidths=0.6, zorder=5)
    ax.scatter(inst.robots[unmatched, 0], inst.robots[unmatched, 1], s=24, c=ORANGE, edgecolors="white",
               linewidths=0.7, zorder=5)
    lead = plan.positions(rr.t_sigma)[rr.leader]
    ax.scatter([lead[0]], [lead[1]], s=170, marker="*", c=INK, edgecolors="white", linewidths=0.8, zorder=6)
    frame(ax)
    sheet.heading(2, "(c) Rendezvous: relay to one leader",
                  f"Strategy 4, n = {n}, {RC} = {r}: {b}×{b} cells.\n"
                  f"Relays: columns → middle row → center, done at t = {rr.t_sigma:.2f}.")
    sheet.legend_below(2, [dot(ORANGE, f"unmatched: {int(unmatched.sum())}"),
                           dot(BLUE, f"matched in cell: {int(m.sum())}", size=5),
                           Line2D([], [], color=INK, lw=1.2, marker=">", ms=4.5, label="relay leg (retraced)"),
                           dot(INK, "leader", marker="*", size=12),
                           line(FAINT, "final assignment", 1.0),
                           Patch(fc=SHADE, label="middle row, center")], 2)


def d_ratios():
    """Mean D_n / D*_n per curve of panel (d), one value per n."""
    r = D["r_comm"]
    b = math.ceil(math.sqrt(2) / r)
    k = math.isqrt(b)
    keys = ("s3", "s4", "s5", "s2", "s2k")
    mean = {key: [] for key in keys}
    for n in D["ns"]:
        acc = {key: [] for key in keys}
        for seed in D["seeds"]:
            inst = random_instance(n, seed, generator="numpy")
            p3 = solve(inst, 3, r_comm=r)
            ds = p3.meta["optimal_cost"]
            acc["s3"].append(p3.D / ds)
            acc["s4"].append(solve(inst, 4, r_comm=r).D / ds)
            acc["s5"].append(solve(inst, 5, r_comm=r).D / ds)
            acc["s2"].append(solve(inst, 2, levels=[1, b]).D / ds)
            acc["s2k"].append(solve(inst, 2, levels=[1, k, b]).D / ds)
        for key in keys:
            mean[key].append(float(np.mean(acc[key])))
        print(f"n = {n}: " + ", ".join(f"{key} {mean[key][-1]:.3f}" for key in keys), flush=True)
    return mean


def panel_d(sheet, mean):
    r = D["r_comm"]
    b = math.ceil(math.sqrt(2) / r)
    ax = sheet.axes(3, pad_l=0.55, pad_b=0.5, pad_t=0.05)
    ns = np.array(D["ns"])
    ax.axhline(1, color=RULE, lw=1.0, zorder=0)
    # markers as in docs/results (Table II); dashed = Strategy 2 on the same levels, in the same color
    spec = [("s3", ORANGE, "-", "o", "Strategy 3 (1 level)"),
            ("s4", BLUE, "-", "s", "Strategy 4 (2 levels)"),
            ("s5", AQUA, "-", "^", "Strategy 5 (3 levels)"),
            ("s2", BLUE, (0, (3, 2)), None, "Strategy 2, same 2 levels"),
            ("s2k", AQUA, (0, (3, 2)), None, "Strategy 2, same 3 levels")]
    for key, col, ls, marker, label in spec:
        solid = ls == "-"
        ax.plot(ns, mean[key], color=col, ls=ls, lw=2.0 if solid else 1.6, marker=marker, ms=5, mec="white",
                mew=0.8, label=label, zorder=3 if solid else 2)
    ax.set_xscale("log")
    ax.set_xticks(ns, [f"{v:,}" for v in ns])
    ax.minorticks_off()
    ax.set_xlabel("robots n", fontsize=9.5)
    ax.set_ylabel(r"$D_n\,/\,D^*_n$", fontsize=10.5)
    ax.tick_params(labelsize=9.5, length=3, color=RULE)
    ax.grid(axis="y", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.legend(loc="upper right", frameon=False, fontsize=9.5, handlelength=1.8, labelspacing=0.35)
    sheet.heading(3, "(d) The relay cost fades as n grows",
                  f"{RC} = {r} ({b}×{b} cells), mean of {len(D['seeds'])} instances.\n"
                  f"Dashed: the same levels without relays.")


def main(out_dir=HERE):
    mean = d_ratios()
    for name, cols, width in LAYOUTS:
        sheet = Sheet(cols, width)
        panel_a(sheet)
        panel_b(sheet)
        panel_c(sheet)
        panel_d(sheet, mean)
        out = os.path.join(out_dir, name)
        sheet.fig.savefig(out, dpi=DPI, metadata={"Software": None}, pil_kwargs={"optimize": True})
        plt.close(sheet.fig)
        print("wrote", os.path.relpath(out))


if __name__ == "__main__":
    main(*sys.argv[1:])
