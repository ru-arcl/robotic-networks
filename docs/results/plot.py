"""Draw the comparison plots (ours vs. the paper) from the JSON results.

Usage: ``python docs/results/plot.py [RESULTS_DIR]`` (default: this directory).
The paper's values always come from ``paper_values.json`` beside this file.
``scripts/reproduce.py`` calls :func:`main` after every run.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.ticker import FixedLocator, NullFormatter  # noqa: E402

HERE = Path(__file__).resolve().parent

SURFACE, INK, INK2, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df"
PAPER = "#6f6e69"  # neutral: the published values
BLUE, ORANGE, AQUA = "#2a78d6", "#eb6834", "#1baf7a"  # ours: categorical slots 1-3
R_LABEL = {"0.16": "r_comm = 0.16 (m = 81)", "0.09": "r_comm = 0.09 (m = 256)",
           "0.057": "r_comm = 0.057 (m = 625)", "0.04": "r_comm = 0.04 (m = 1296)"}
N_TICKS = [100, 1000, 10000]

plt.rcParams.update({
    "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
    "axes.edgecolor": GRID, "axes.labelcolor": INK2, "axes.titlecolor": INK, "axes.titlesize": 10,
    "axes.labelsize": 9, "xtick.color": INK2, "ytick.color": INK2, "xtick.labelsize": 8,
    "ytick.labelsize": 8, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
    "axes.axisbelow": True, "legend.frameon": False, "legend.fontsize": 8.5, "font.size": 9,
    "lines.linewidth": 1.4, "lines.markersize": 5, "errorbar.capsize": 2.5,
})

PAPER_STYLE = dict(color=PAPER, ls="--", marker="o", mfc=SURFACE, mec=PAPER, lw=1.2, zorder=2)


def ours_style(color, marker="o"):
    return dict(color=color, ls="-", marker=marker, mfc=color, mec=SURFACE, mew=0.8, zorder=3)


def _load(path):
    path = Path(path)
    return json.loads(path.read_text()) if path.exists() else None


def _logx(ax):
    ax.set_xscale("log")
    ax.xaxis.set_major_locator(FixedLocator(N_TICKS))
    ax.set_xticklabels([str(t) for t in N_TICKS])
    ax.xaxis.set_minor_formatter(NullFormatter())
    ax.set_xlim(75, 13000)


def _legend(fig, handles, labels, ncol=None):
    fig.legend(handles, labels, loc="upper center", ncol=ncol or len(handles), bbox_to_anchor=(0.5, 0.995))


def _save(fig, out, name, top=0.86):
    fig.tight_layout(rect=(0, 0, 1, top))
    fig.savefig(out / name, dpi=150)
    plt.close(fig)
    return out / name


def _handle(style):
    return Line2D([], [], **{k: v for k, v in style.items() if k != "zorder"})


def _shift(xs, f):
    return [x * f for x in xs]


# ---------------------------------------------------------------- figures

def plot_fig6(res, pv, out):
    fig, ax = plt.subplots(figsize=(7.2, 3.6))
    p = pv["fig6"]
    ax.plot(p["n"], p["mean"], ms=3.5, **PAPER_STYLE)
    pts = res["results"]["points"]
    n = [q["n"] for q in pts]
    m = [q["mean"] for q in pts]
    s = [q["std"] for q in pts]
    ax.fill_between(n, [a - b for a, b in zip(m, s)], [a + b for a, b in zip(m, s)], color=BLUE, alpha=0.12,
                    lw=0, zorder=1)
    ax.plot(n, m, ms=3.5, **ours_style(BLUE))
    for y in (0.4, 0.5):
        ax.axhline(y, color=INK2, lw=0.8, ls=":", zorder=1)
    ax.text(11000, 0.505, "band claimed for 200 <= n <= 10000", ha="right", va="bottom", fontsize=7.5, color=INK2)
    ax.set_xscale("log")
    ax.set_xlim(4, 12000)
    ax.set_ylim(0.25, 0.75)
    ax.set_xlabel("n (number of robots)")
    ax.set_ylabel("D*_n / sqrt(n log n)")
    ax.set_title("Fig. 6: optimal assignment cost, normalized")
    runs = res["results"]["runs"]
    _legend(fig, [_handle(PAPER_STYLE), _handle(ours_style(BLUE)),
                  plt.Rectangle((0, 0), 1, 1, color=BLUE, alpha=0.12)],
            ["paper (digitized), n <= 1000", f"ours, mean of {runs} runs", "ours, +-1 std over runs"])
    return _save(fig, out, "fig6.png", top=0.88)


def plot_fig9(res, pv, out):
    rs = list(pv["fig9"]["percent_connected"])
    fig, axes = plt.subplots(1, len(rs), figsize=(12, 3.0), sharey=True)
    pts = res["results"]["points"]
    for ax, r in zip(axes, rs):
        ax.plot(pv["fig9"]["k"], pv["fig9"]["percent_connected"][r], **PAPER_STYLE)
        mine = [q for q in pts if f"{q['r_comm']:g}" == r]
        ax.plot([q["k"] for q in mine], [100 * q["connected"] for q in mine], **ours_style(BLUE))
        ax.set_title(f"r_comm = {r}")
        ax.set_xticks(range(1, 7))
        ax.set_xlabel("n / (-log r / r^2)")
        ax.set_ylim(-3, 105)
    axes[0].set_ylabel("% of trials with connected G(0)")
    trials = res["results"]["trials"]
    _legend(fig, [_handle(PAPER_STYLE), _handle(ours_style(BLUE))],
            ["paper (digitized, 1000 trials)", f"ours ({trials} trials)"])
    return _save(fig, out, "fig9.png", top=0.84)


def plot_table1(res, pv, out):
    t = pv["table1"]
    rows = res["results"]["rows"]
    rs = [f"{r:g}" for r in t["r_comm"]]
    fig, axes = plt.subplots(1, len(t["prob"]), figsize=(12, 3.2), sharey=True)
    x = list(range(len(rs)))
    p1 = PAPER_STYLE
    p2 = dict(PAPER_STYLE, marker="^")
    for ax, p in zip(axes, t["prob"]):
        pk = f"{p:g}"
        mine = {f"{q['r_comm']:g}": q for q in rows if q["prob"] == p}
        ax.axhline(p, color=INK, lw=0.8, ls=":", zorder=1)
        ax.plot(x, [t["cells"][pk][r][0] for r in rs], **p1)
        ax.plot(x, [t["cells"][pk][r][1] for r in rs], **p2)
        ax.plot(x, [mine[r]["eq4"]["connected"] for r in rs], **ours_style(BLUE))
        ax.plot(x, [mine[r]["eq7"]["connected"] for r in rs], **ours_style(ORANGE, "^"))
        ax.plot(x, [mine[r]["eq7_side_r"]["connected"] for r in rs], **ours_style(AQUA, "s"))
        ax.set_xticks(x)
        ax.set_xticklabels(rs)
        ax.set_xlabel("r_comm")
        ax.set_title(f"target probability {pk}")
        ax.set_ylim(-0.04, 1.06)
    axes[0].set_ylabel("P(G(0) connected)")
    _legend(fig, [_handle(p1), _handle(ours_style(BLUE)), _handle(p2), _handle(ours_style(ORANGE, "^")),
                  _handle(ours_style(AQUA, "s")), Line2D([], [], color=INK, lw=0.8, ls=":")],
            ["paper, n from eq. (4)", "ours, n from eq. (4)", "paper, n from eq. (7)", "ours, n from eq. (7)",
             "ours, eq. (7) with ceil(1/r) squares per side", "target probability"], ncol=6)
    return _save(fig, out, "table1.png", top=0.84)


def _grid(title, ylabel):
    fig, axes = plt.subplots(2, 2, figsize=(9.5, 6.6))
    fig.suptitle(title, y=0.952, fontsize=11, color=INK)
    for ax in axes.flat:
        _logx(ax)
    for ax in axes[1]:
        ax.set_xlabel("n (number of robots)")
    for ax in axes[:, 0]:
        ax.set_ylabel(ylabel)
    return fig, axes


def _strategy_fig(res, pv, out, fig_id, key, kind, title, ylabel, picks=True, floor=None):
    s = res["results"]["summary"]
    ns = s["n"]
    p = pv[fig_id]
    fig, axes = _grid(title, ylabel)
    keys = [(f"{key}_first", BLUE, "o", "ours, pick = first"),
            (f"{key}_optimal", ORANGE, "s", "ours, pick = optimal")] if picks else [(key, BLUE, "o", "ours")]
    for ax, r in zip(axes.flat, ["0.16", "0.09", "0.057", "0.04"]):
        if "sd" in p:
            ax.errorbar(p["n"], p["mean"][r], yerr=p["sd"][r], **PAPER_STYLE)
        else:
            ax.plot(p["n"], p["mean"][r], **PAPER_STYLE)
        for j, (k, color, marker, _) in enumerate(keys):
            d = s["by_r"][r][kind][k]
            shift = 1.0 if len(keys) == 1 else (0.96, 1.04)[j]
            ax.errorbar(_shift(ns, shift), d["mean"], yerr=d["std"], **ours_style(color, marker))
        if floor is not None:
            ax.axhline(floor, color=INK2, lw=0.8, ls=":", zorder=1)
        ax.set_title(R_LABEL[r])
    paper_label = "paper (digitized, +-1 std)" if "sd" in p else "paper (digitized)"
    _legend(fig, [_handle(PAPER_STYLE)] + [_handle(ours_style(c, mk)) for _, c, mk, _ in keys],
            [paper_label] + [f"{lab}, mean +-1 std" for *_, lab in keys])
    return _save(fig, out, f"{fig_id}.png", top=0.95)


def plot_fig12(res, pv, out):
    s = res["results"]["summary"]
    ns = s["n"]
    p = pv["fig12"]
    fig, ax = plt.subplots(figsize=(6.4, 3.8))
    ax.errorbar(p["n"], p["mean"]["0.16"], yerr=p["sd"]["0.16"], **PAPER_STYLE)
    for j, (pick, color, marker) in enumerate((("first", BLUE, "o"), ("optimal", ORANGE, "s"))):
        d = s["by_r"]["0.16"]["D_ratio"][f"s4_{pick}"]
        ax.errorbar(_shift(ns, (0.95, 1.05)[j]), d["mean"], yerr=d["std"], **ours_style(color, marker))
    _logx(ax)
    ax.set_xlabel("n (number of robots)")
    ax.set_ylabel("D_n / D*_n")
    ax.set_title("Fig. 12: Strategy 4, r_comm = 0.16 (m = 81)")
    _legend(fig, [_handle(PAPER_STYLE), _handle(ours_style(BLUE)), _handle(ours_style(ORANGE, "s"))],
            ["paper (digitized), +-1 std", "ours, pick = first", "ours, pick = optimal"])
    return _save(fig, out, "fig12.png", top=0.88)


def plot_table2(res, pv, out):
    t = pv["table2"]
    rows = res["results"]["rows"]
    ns = [q["n"] for q in rows]
    fig, axes = _grid("Table II: time to compute the assignment", "seconds")
    styles = (("s3", BLUE, "o", "Strategy 3"), ("s4", ORANGE, "s", "Strategy 4"), ("s5", AQUA, "^", "Strategy 5"))
    for ax, r in zip(axes.flat, ["0.16", "0.09", "0.057", "0.04"]):
        for key, color, marker, _ in styles:
            ax.plot(t["n"], t[key][r], color=color, ls="--", marker=marker, mfc=SURFACE, mec=color, lw=1.0)
            mine = [q[key] if key == "s3" else q[key].get(r) for q in rows]
            ax.plot(ns, mine, **ours_style(color, marker))
        ax.set_yscale("log")
        ax.set_title(R_LABEL[r])
    handles = [_handle(ours_style(c, mk)) for _, c, mk, _ in styles]
    labels = [lab for *_, lab in styles]
    handles += [Line2D([], [], color=INK2, ls="--", marker="o", mfc=SURFACE, mec=INK2, lw=1.0),
                Line2D([], [], color=INK2, ls="-", marker="o", mfc=INK2, mec=SURFACE, lw=1.4)]
    labels += ["paper (printed; Java, Hungarian)", "ours (SciPy, this machine)"]
    _legend(fig, handles, labels)
    return _save(fig, out, "table2.png", top=0.95)


def main(results_dir=HERE) -> list:
    out = Path(results_dir)
    pv = json.loads((HERE / "paper_values.json").read_text())
    made = []
    for name, fn in (("fig6", plot_fig6), ("fig9", plot_fig9), ("table1", plot_table1), ("table2", plot_table2)):
        res = _load(out / f"{name}.json")
        if res:
            made.append(fn(res, pv, out))
    res = _load(out / "strategies.json")
    if res:
        made += [
            _strategy_fig(res, pv, out, "fig10", "s3", "D_ratio", "Fig. 10: Strategy 3 (rendezvous), D_n / D*_n",
                          "D_n / D*_n", picks=False, floor=1.0),
            _strategy_fig(res, pv, out, "fig11", "s4", "D_ratio",
                          "Fig. 11: Strategy 4 (two-level hierarchical rendezvous), D_n / D*_n", "D_n / D*_n"),
            plot_fig12(res, pv, out),
            _strategy_fig(res, pv, out, "fig13", "s5", "D_ratio",
                          "Fig. 13: Strategy 5 (three-level hierarchical rendezvous), D_n / D*_n", "D_n / D*_n"),
            _strategy_fig(res, pv, out, "fig14", "s2two", "D_ratio",
                          "Fig. 14: Strategy 2 with levels [1, b] (no rendezvous), D_n / D*_n", "D_n / D*_n"),
            _strategy_fig(res, pv, out, "fig15", "s2three", "D_ratio",
                          "Fig. 15: Strategy 2 with levels [1, sqrt b, b] (no rendezvous), D_n / D*_n", "D_n / D*_n"),
            _strategy_fig(res, pv, out, "fig16", "s4", "T_ratio", "Fig. 16: total completion time, T_n(4) / T_n(3)",
                          "T_n(4) / T_n(3)", floor=1.0),
            _strategy_fig(res, pv, out, "fig17", "s5", "T_ratio", "Fig. 17: total completion time, T_n(5) / T_n(3)",
                          "T_n(5) / T_n(3)", floor=1.0),
        ]
    return made


if __name__ == "__main__":
    for path in main(sys.argv[1] if len(sys.argv) > 1 else HERE):
        print(path.name)
