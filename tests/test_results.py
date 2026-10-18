"""docs/results/ comes from this code: the settings of ``reproduce.py --full``, the seeds, and a few recomputed entries."""

import importlib.util
import inspect
import itertools
import json
import math
import os
import shutil
import sys

import pytest

from robotic_networks import experiments as E

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESULTS = os.path.join(ROOT, "docs", "results")
NAMES = ("fig6", "fig9", "table1", "strategies", "table2")


def _reproduce():
    """scripts/reproduce.py as a module, leaving sys.path and sys.dont_write_bytecode as they were."""
    spec = importlib.util.spec_from_file_location("reproduce", os.path.join(ROOT, "scripts", "reproduce.py"))
    mod = importlib.util.module_from_spec(spec)
    saved, no_bytecode = list(sys.path), sys.dont_write_bytecode
    sys.dont_write_bytecode = True  # no __pycache__ in scripts/
    try:
        spec.loader.exec_module(mod)
    finally:
        sys.path[:] = saved
        sys.dont_write_bytecode = no_bytecode
    return mod


def _published(name):
    with open(os.path.join(RESULTS, f"{name}.json")) as f:
        return json.load(f)


def _close(got, want, where="results"):
    """Equal JSON values; floats to the 7 significant digits the JSON keeps."""
    if isinstance(want, float) or isinstance(got, float):
        assert math.isclose(got, want, rel_tol=1e-6, abs_tol=1e-12), (where, got, want)
    elif isinstance(want, dict):
        assert isinstance(got, dict) and got.keys() == want.keys(), (where, sorted(got), sorted(want))
        for k in want:
            _close(got[k], want[k], f"{where}.{k}")
    elif isinstance(want, list):
        assert isinstance(got, (list, tuple)) and len(got) == len(want), (where, got, want)
        for k, (g, w) in enumerate(zip(got, want)):
            _close(g, w, f"{where}[{k}]")
    else:
        assert got == want, (where, got, want)


@pytest.mark.parametrize("name", NAMES)
def test_published_results_use_the_full_settings_and_default_seeds(name):
    doc = _published(name)
    meta, res = doc["meta"], doc["results"]
    full = _reproduce().FULL[name]
    assert meta["experiment"] == name and meta["mode"] == "full"
    assert meta["settings"] == {k: list(v) if isinstance(v, tuple) else v for k, v in full.items()}
    assert res["seed"] == inspect.signature(getattr(E, name)).parameters["seed"].default


def test_published_results_cover_the_default_parameters():
    fig9 = _published("fig9")["results"]
    assert [(p["r_comm"], p["k"]) for p in fig9["points"]] == list(itertools.product(E.R_CONNECT, range(1, 7)))
    table1 = _published("table1")["results"]
    assert [(r["prob"], r["r_comm"]) for r in table1["rows"]] == list(itertools.product(E.PROBS, E.R_CONNECT))
    for name in ("strategies", "table2"):
        assert _published(name)["results"]["r_comm"] == list(E.R_STRATEGY)
    assert _published("strategies")["results"]["picks"] == list(E.PICKS)


def test_fig9_entries_recompute():
    res = _published("fig9")["results"]
    want = [p for p in res["points"] if (p["r_comm"], p["k"]) in {(0.2, 1), (0.2, 2), (0.1, 1)}]
    got = E.fig9((0.2, 0.1), (1, 2), trials=res["trials"], seed=res["seed"], workers=1)["points"]
    got = [p for p in got if (p["r_comm"], p["k"]) != (0.1, 2)]
    assert all(0 < p["connected"] < 1 for p in want)
    _close(got, want, "fig9")


def test_table1_entries_recompute():
    res = _published("table1")["results"]
    rows = [r for r in res["rows"] if r["r_comm"] == 0.2]
    cases = [(row[col]["n"], 0.2) for row in rows for col in ("eq4", "eq7_side_r")]
    for row in rows:
        assert {col: row[col]["n"] for col in E.TABLE1_COLUMNS} == E.table1_n(row["prob"], 0.2)
    rates = E.connectivity_rates(cases, res["trials"], res["seed"], workers=1)
    _close(rates, [row[col]["connected"] for row in rows for col in ("eq4", "eq7_side_r")], "table1")
    assert sum(0 < r < 1 for r in rates) >= 6


def test_fig6_entries_recompute():
    res = _published("fig6")["results"]
    got = E.fig6((5, 10), runs=res["runs"], seed=res["seed"], workers=1)["points"]
    _close(got, res["points"][:2], "fig6")


def test_strategies_record_recomputes():
    res = _published("strategies")["results"]
    want = next(rec for rec in res["records"] if rec["n"] == 100 and rec["instance"] == 0)
    got = E.strategy_case(100, 0, res["seed"], tuple(res["r_comm"]), tuple(res["picks"]))
    _close(got, want, "strategies")


def test_plot_only_needs_existing_results(tmp_path, capsys):
    repro = _reproduce()
    missing = tmp_path / "typo"
    with pytest.raises(SystemExit) as e:
        repro.main(["--plot-only", "--out", str(missing)])
    assert e.value.code == 2 and not missing.exists()
    (tmp_path / "empty").mkdir()
    with pytest.raises(SystemExit):
        repro.main(["--plot-only", "--out", str(tmp_path / "empty")])
    assert "error:" in capsys.readouterr().err


def test_plot_only_redraws_from_json(tmp_path, capsys, monkeypatch):
    pytest.importorskip("matplotlib")
    repro = _reproduce()
    monkeypatch.syspath_prepend(RESULTS)  # reproduce.py imports docs/results/plot.py
    monkeypatch.setattr(sys, "dont_write_bytecode", True)  # no __pycache__ in docs/results
    shutil.copy(os.path.join(RESULTS, "fig9.json"), tmp_path)
    assert repro.main(["--plot-only", "--out", str(tmp_path)]) == 0
    assert "plot: fig9.png" in capsys.readouterr().out and (tmp_path / "fig9.png").is_file()
