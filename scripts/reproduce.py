"""Reproduce the simulations of Section VII and compare them with the paper.

    python scripts/reproduce.py --quick                 # smoke run, under 2 minutes
    python scripts/reproduce.py --full                  # paper scale
    python scripts/reproduce.py --full --only fig9,table1
    python scripts/reproduce.py --plot-only             # redraw the PNGs from the JSON

``--full`` writes ``docs/results/<experiment>.json`` and the comparison plots
``docs/results/*.png``; ``--quick`` writes to ``build/results-quick/`` unless
``--out`` says otherwise. Experiments: fig6, fig9, table1, strategies (Figs.
10-17; ``fig10`` ... ``fig17`` are accepted as aliases) and table2. The paper's
values are in ``docs/results/paper_values.json``. The plots need matplotlib
(``pip install ".[plot]"``); without it we write the JSON only.
"""

from __future__ import annotations

import argparse
import datetime
import importlib.util
import json
import math
import os
import platform
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.dont_write_bytecode = True  # no __pycache__ in the source tree
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "docs" / "results"))

import numpy as np  # noqa: E402
import scipy  # noqa: E402

from robotic_networks import experiments as E  # noqa: E402

EXPERIMENTS = ("fig6", "fig9", "table1", "strategies", "table2")
ALIASES = {f"fig{i}" for i in range(10, 18)}  # Figs. 10-17 all come from "strategies"

FULL = {
    "fig6": dict(ns=E.N_FIG6 + (2000, 5000, 10000), runs=25),
    "fig9": dict(trials=1000),
    "table1": dict(trials=1000),
    "strategies": dict(ns=E.N_STRATEGY, instances=10),
    "table2": dict(ns=E.N_STRATEGY, instances=3),
}
QUICK = {
    "fig6": dict(ns=(5, 10, 20, 50, 100, 200, 500, 1000), runs=5),
    "fig9": dict(trials=50),
    "table1": dict(trials=50),
    "strategies": dict(ns=(100, 200, 500, 1000), instances=3),
    "table2": dict(ns=(100, 200, 500, 1000), instances=1),
}
PAPER = {"fig6": "Fig. 6", "fig9": "Fig. 9", "table1": "Table I", "strategies": "Figs. 10-17",
         "table2": "Table II"}


def _cpu() -> str:
    try:
        for line in Path("/proc/cpuinfo").read_text().splitlines():
            if line.startswith("model name"):
                return line.split(":", 1)[1].strip()
    except OSError:
        pass
    return platform.processor() or platform.machine()


def _round(x, digits=7):
    """Floats to ``digits`` significant digits, recursively (smaller, stable JSON)."""
    if isinstance(x, float):
        return float(f"{x:.{digits}g}") if math.isfinite(x) else None
    if isinstance(x, dict):
        return {k: _round(v, digits) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_round(v, digits) for v in x]
    return x


def run(name, settings, args, mode) -> dict:
    kwargs = dict(settings)
    if name != "table2":
        kwargs.update(workers=args.workers, mem_gb=args.mem_gb)
    t = time.perf_counter()
    result = getattr(E, name)(**kwargs)
    seconds = time.perf_counter() - t
    meta = {
        "experiment": name, "paper": PAPER[name], "mode": mode,
        "command": "python scripts/reproduce.py --" + mode + f" --only {name}",
        "settings": {k: (list(v) if isinstance(v, tuple) else v) for k, v in settings.items()},
        "runtime_s": round(seconds, 1), "date": datetime.date.today().isoformat(),
        "workers": 1 if name == "table2" else (args.workers or os.cpu_count()),
        "python": platform.python_version(), "numpy": np.__version__, "scipy": scipy.__version__,
        "cpu": _cpu(),
    }
    return {"meta": meta, "results": _round(result)}


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--quick", action="store_true", help="small sizes, under 2 minutes")
    mode.add_argument("--full", action="store_true", help="paper scale")
    mode.add_argument("--plot-only", action="store_true", help="only redraw the PNGs from existing JSON")
    p.add_argument("--only", default=None, help="comma-separated subset of " + ",".join(EXPERIMENTS))
    p.add_argument("--out", default=None, help="output directory (default docs/results, or build/results-quick)")
    p.add_argument("--workers", type=int, default=None, help="worker processes (default: all cores)")
    p.add_argument("--mem-gb", type=float, default=None, help="memory budget of the workers (default: half the RAM)")
    args = p.parse_args(argv)

    names = list(EXPERIMENTS)
    if args.only:
        wanted = {w.strip() for w in args.only.split(",")}
        wanted = {"strategies" if w in ALIASES else w for w in wanted}
        unknown = wanted - set(EXPERIMENTS)
        if unknown:
            p.error(f"unknown experiment(s): {', '.join(sorted(unknown))}")
        names = [n for n in EXPERIMENTS if n in wanted]
    can_plot = importlib.util.find_spec("matplotlib") is not None
    if args.plot_only and not can_plot:
        p.error('--plot-only needs matplotlib: pip install ".[plot]"')
    out = Path(args.out) if args.out else ROOT / ("build/results-quick" if args.quick else "docs/results")
    if args.plot_only:
        if not any((out / f"{name}.json").is_file() for name in EXPERIMENTS):
            p.error(f"--plot-only: no results ({', '.join(n + '.json' for n in EXPERIMENTS)}) in {out}")
    else:
        out.mkdir(parents=True, exist_ok=True)
        settings = FULL if args.full else QUICK
        label = "full" if args.full else "quick"
        for name in names:
            print(f"{name}: running ({PAPER[name]}) ...", flush=True)
            doc = run(name, settings[name], args, label)
            path = out / f"{name}.json"
            path.write_text(json.dumps(doc, indent=1) + "\n")
            print(f"{name}: {doc['meta']['runtime_s']} s -> {path.relative_to(ROOT) if path.is_relative_to(ROOT) else path}",
                  flush=True)
    if not can_plot:
        print('plots skipped: matplotlib is not installed (pip install ".[plot]" to draw the PNGs)')
        return 0
    import plot  # docs/results/plot.py

    for path in plot.main(out):
        print("plot:", path.name)
    return 0


if __name__ == "__main__":
    sys.exit(main())
