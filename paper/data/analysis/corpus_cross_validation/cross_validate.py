"""Cross-validation of the corpus-sized constants of OpenRocket Plus.

Several base-drag and friction constants that are on in production were sized against the 24
SimVReal flights, so the corpus error measured with them is partly in-sample. This script estimates
the out-of-sample error of the whole procedure: inside every fold the constants are refitted on the
training flights alone (minimum mean |error| over the campaign grid, as during development) and the
held-out flights are scored with the refitted values.

Input: the prediction matrix written by CorpusCrossValidationCampaignTest (one TSV per shard,
columns config, sub, rounded, sleeve, ramp, haircut, flight, set, record, real_ft, compared_ft,
err_pct, status). Every flight is flown under every configuration; signed error is
(predicted - measured) / measured in percent, barometric records scored as altimeter readings.

Run (the committed matrix, or the campaign's shard files):
    python cross_validate.py prediction_matrix.tsv.gz

Writes cv_summary.md, cv_folds.csv and cv_external.csv next to this script. Fixed RNG seed.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
SEED = 20261109
N_BOOT = 20000
N_REPEAT_KFOLD = 200

# Flights used while the corpus-sized constants were developed (SimVRealBenchmarkTest.DEVELOPMENT_LOCK,
# frozen 2026-05-01), in the flight names of the published-table metadata.
DEV_LOCK = {
    "Thunder & Lightning", "EZI-65", "Raven", "Don't Debate This", "Proteus 6",
    "Full Metal Jacket - BALLS 005", "Full Metal Jacket - Black Rock-6", "A-601",
    "AeroPac 104K ft Two-Stage Rocket",
}

# Flights that share a builder, airframe family or event, so their errors are not independent.
# Rocket files whose comments credit Ray Kinsel; the Caliber Isp teams flew one kit per event.
GROUPS = {
    "Kinsel": {"A-601", "Torrent", "Rabia", "Rabia - Short Fin Can", "Blister"},
    "Caliber Isp 04": {"Caliber Isp 04 AVTC Team 1", "Caliber Isp 04 AVTC Team 2", "Caliber Isp 04 AVTC Team 3"},
    "Caliber Isp 05": {"Caliber Isp 05 ARO-414 (Team Columbia)", "Caliber Isp 05 ARO-414 (Team Discovery)"},
    "Full Metal Jacket": {"Full Metal Jacket - BALLS 005", "Full Metal Jacket - Black Rock-6"},
}

PARAMS = ["sub", "rounded", "sleeve", "ramp", "haircut"]
PRODUCTION = {"sub": 0.30, "rounded": 1.00, "sleeve": 1.35, "ramp": 1.0, "haircut": 0.6}
# Grid extent per parameter, for the tie-break distance to production.
SPAN = {"sub": 0.60, "rounded": 0.70, "sleeve": 1.20, "ramp": 1.3, "haircut": 1.2}


def group_of(flight: str) -> str:
    for g, members in GROUPS.items():
        if flight in members:
            return g
    return flight


def load(paths: list[Path]) -> pd.DataFrame:
    df = pd.concat([pd.read_csv(p, sep="\t", keep_default_na=False, na_values=[""]) for p in paths],
                   ignore_index=True)
    bad = df[df["status"] != "ok"]
    if len(bad):
        print(f"warning: {len(bad)} runs did not end normally; they count as failures", file=sys.stderr)
    return df


def summarise(errors: np.ndarray) -> dict:
    a = np.abs(errors)
    return {"n": len(errors), "mae": a.mean(), "mean": errors.mean(), "w10": 100 * (a < 10).mean(),
            "w5": 100 * (a < 5).mean(), "max": a.max()}


def boot_ci(values: np.ndarray, stat, rng) -> tuple[float, float]:
    idx = rng.integers(0, len(values), size=(N_BOOT, len(values)))
    s = np.array([stat(values[i]) for i in idx])
    return float(np.percentile(s, 2.5)), float(np.percentile(s, 97.5))


class Matrix:
    """Signed errors: rows = grid configurations, columns = flights."""

    def __init__(self, df: pd.DataFrame, flights: list[str]):
        grid = df[df["config"].str.startswith("grid:")]
        piv = grid.pivot_table(index="config", columns="flight", values="err_pct", aggfunc="first")
        piv = piv[flights]
        if piv.isna().any().any():
            raise SystemExit("grid matrix has missing or failed runs: " + str(piv.columns[piv.isna().any()].tolist()))
        self.configs = list(piv.index)
        self.err = piv.to_numpy()
        params = grid.drop_duplicates("config").set_index("config").loc[self.configs, PARAMS]
        self.params = params.to_numpy(dtype=float)
        prod = np.array([PRODUCTION[p] for p in PARAMS])
        span = np.array([SPAN[p] for p in PARAMS])
        self.dist = np.abs((self.params - prod) / span).sum(axis=1)
        self.flights = flights

    def fit(self, train: np.ndarray) -> int:
        """Configuration of least training mean |error|; ties go to the one nearest production."""
        mae = np.abs(self.err[:, train]).mean(axis=1)
        best = mae.min()
        cand = np.flatnonzero(mae <= best + 1e-9)
        return int(cand[np.argmin(self.dist[cand])])


def cross_validate(m: Matrix, folds: list[np.ndarray]) -> tuple[np.ndarray, list[int]]:
    """Held-out signed error of every flight, and the configuration fitted in each fold."""
    n = len(m.flights)
    out = np.full(n, np.nan)
    chosen = []
    for test in folds:
        train = np.setdiff1d(np.arange(n), test)
        c = m.fit(train)
        chosen.append(c)
        out[test] = m.err[c, test]
    return out, chosen


def fmt_params(m: Matrix, c: int) -> str:
    return ", ".join(f"{p} {v:g}" for p, v in zip(PARAMS, m.params[c]))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tsv", nargs="+", type=Path)
    args = ap.parse_args()
    rng = np.random.default_rng(SEED)
    df = load(args.tsv)

    corpus = sorted(df.loc[df["set"] == "overlap", "flight"].unique())
    external = sorted(df.loc[df["set"] == "new", "flight"].unique())
    n = len(corpus)
    m = Matrix(df, corpus)
    ext = Matrix(df, external)
    assert m.configs == ext.configs

    def named(name: str, flights: list[str]) -> np.ndarray:
        s = df[df["config"] == name].set_index("flight")["err_pct"]
        return s.loc[flights].to_numpy(dtype=float)

    # "corpusConstants": the constants at their sized values (production until 2026-11; the
    # campaign called this configuration "production" before the defaults changed).
    tuned_name = "corpusConstants" if (df["config"] == "corpusConstants").any() else "production"
    prod = named(tuned_name, corpus)
    prod_ext = named(tuned_name, external)

    # In-sample: production and the grid optimum on all 24 flights.
    c_all = m.fit(np.arange(n))
    insample_best = m.err[c_all]

    # Cross-validation schemes.
    loo, loo_chosen = cross_validate(m, [np.array([i]) for i in range(n)])
    groups = sorted({group_of(f) for f in corpus})
    group_folds = [np.array([i for i, f in enumerate(corpus) if group_of(f) == g]) for g in groups]
    logo, logo_chosen = cross_validate(m, group_folds)
    kfold_mae = []
    for _ in range(N_REPEAT_KFOLD):
        perm = rng.permutation(n)
        folds = [perm[k::5] for k in range(5)]
        e, _ = cross_validate(m, folds)
        kfold_mae.append(np.abs(e).mean())
    kfold_mae = np.array(kfold_mae)

    # Temporal split: fit on the development flights only, score the 15 added later.
    dev = np.array([i for i, f in enumerate(corpus) if f in DEV_LOCK])
    later = np.array([i for i, f in enumerate(corpus) if f not in DEV_LOCK])
    c_dev = m.fit(dev)

    rows = []

    def row(label: str, e: np.ndarray, note: str = "", ci: bool = True):
        s = summarise(e)
        lo, hi = boot_ci(e, lambda x: np.abs(x).mean(), rng) if ci else (np.nan, np.nan)
        rows.append({"estimate": label, **s, "mae_ci_lo": lo, "mae_ci_hi": hi, "note": note})

    row("Corpus-sized constants at their sized values, in-sample", prod, "former headline; constants sized on these flights")
    row("Grid optimum on all 24, in-sample", insample_best, fmt_params(m, c_all))
    row("Leave-one-flight-out, refitted per fold", loo)
    row("Leave-one-group-out, refitted per fold", logo, f"{len(groups)} groups (builder/event)")
    for name in sorted(df.loc[df["config"].str.startswith("external:"), "config"].unique()):
        row("No corpus-sized constants" + ("" if name == "external:noCorpusConstants" else " + " + name.split("+", 1)[1]) + (" (production since 2026-11)" if name == "external:noCorpusConstants" else ""), named(name, corpus), "nothing fitted to the corpus")
    summary = pd.DataFrame(rows)

    later_fit = m.err[c_dev, later]
    later_prod = prod[later]
    later_ext = named("external:noCorpusConstants", corpus)[later]

    # External flights (not in the corpus): production and the all-24 refit.
    ext_rows = []
    for label, e in [("Corpus-sized constants at their sized values", prod_ext), ("Corpus-sized constants refitted on all 24 flights", ext.err[c_all]),
                     ("No corpus-sized constants (production)", named("external:noCorpusConstants", external))]:
        ext_rows.append({"estimate": label, **summarise(e)})

    # Write outputs.
    folds = pd.DataFrame({"flight": corpus, "group": [group_of(f) for f in corpus],
                          "dev_lock": [f in DEV_LOCK for f in corpus], "production_err_pct": prod,
                          "loo_err_pct": loo, "logo_err_pct": logo,
                          "loo_fitted": [fmt_params(m, c) for c in loo_chosen]})
    folds.to_csv(HERE / "cv_folds.csv", index=False, float_format="%.3f")
    ext_df = pd.DataFrame({"flight": external, "production_err_pct": prod_ext,
                           "refit_all24_err_pct": ext.err[c_all],
                           "no_corpus_constants_err_pct": named("external:noCorpusConstants", external)})
    ext_df.to_csv(HERE / "cv_external.csv", index=False, float_format="%.3f")

    md = ["# Cross-validation of the corpus-sized constants", ""]
    md.append(f"Generated by `cross_validate.py` from the `CorpusCrossValidationCampaignTest` prediction matrix "
              f"({len(m.configs)} grid configurations x {n} corpus flights + {len(external)} external flights; "
              f"seed {SEED}, {N_BOOT} bootstrap resamples).")
    md.append("")
    md.append("The refitted constants are the generic finned-base Mach factor at M 0.8 (`sub`), the rounded-fin "
              "and fin-can-sleeve finned-base scales (`rounded`, `sleeve`), the rounded-fin ramp (`ramp`, a "
              "multiplier on 0.95 and 1.15) and the laminar-run haircut coefficient (`haircut`). Values as sized: "
              + ", ".join(f"{p} {v:g}" for p, v in PRODUCTION.items()) + ". In every fold they are refitted "
              "on the training flights by least mean |error| (ties to the nearest production value), as they "
              "were sized during development.")
    md.append("")
    md.append("## 24-flight corpus")
    md.append("")
    md.append("| Estimate | MAE | 95% CI (bootstrap over flights) | Signed mean | Within 10% | Within 5% | Note |")
    md.append("|---|---:|---|---:|---:|---:|---|")
    for r in summary.itertuples():
        ci = f"{r.mae_ci_lo:.2f}-{r.mae_ci_hi:.2f}%" if not np.isnan(r.mae_ci_lo) else ""
        md.append(f"| {r.estimate} | {r.mae:.2f}% | {ci} | {r.mean:+.2f}% | {r.w10:.1f}% | {r.w5:.1f}% | {r.note} |")
    md.append("")
    md.append(f"Repeated 5-fold cross-validation ({N_REPEAT_KFOLD} random partitions): MAE {kfold_mae.mean():.2f}% "
              f"(range {kfold_mae.min():.2f}-{kfold_mae.max():.2f}%).")
    md.append("")
    md.append(f"Optimism of the former in-sample headline (leave-one-out minus in-sample): "
              f"{np.abs(loo).mean() - np.abs(prod).mean():+.2f} points; leave-one-group-out: "
              f"{np.abs(logo).mean() - np.abs(prod).mean():+.2f} points.")
    md.append("")
    md.append("## Development flights -> later flights")
    md.append("")
    md.append(f"Constants fitted on the {len(dev)} development-lock flights alone ({fmt_params(m, c_dev)}), scored on "
              f"the {len(later)} flights added after 2026-05-01:")
    md.append("")
    md.append("| Model on the later flights | MAE | Signed mean |")
    md.append("|---|---:|---:|")
    for label, e in [("Fitted on development flights only", later_fit), ("Corpus-sized constants (sized on the development flights)", later_prod),
                     ("No corpus-sized constants (production)", later_ext)]:
        md.append(f"| {label} | {np.abs(e).mean():.2f}% | {e.mean():+.2f}% |")
    md.append("")
    md.append(f"## External flights ({len(external)} flights of RASAero II's published table outside the corpus)")
    md.append("")
    md.append("Never used to size anything. MESOS 293K (two-stage) is reported separately.")
    md.append("")
    md.append("| Model | MAE | Signed mean | Within 10% |")
    md.append("|---|---:|---:|---:|")
    for r in ext_rows:
        md.append(f"| {r['estimate']} | {r['mae']:.2f}% | {r['mean']:+.2f}% | {r['w10']:.1f}% |")
    md.append("")
    md.append("## Fitted constants per leave-one-out fold")
    md.append("")
    counts = pd.Series([fmt_params(m, c) for c in loo_chosen]).value_counts()
    md.append("| Fitted values | Folds |")
    md.append("|---|---:|")
    for k, v in counts.items():
        md.append(f"| {k} | {v} |")
    md.append("")
    md.append("Per-flight held-out errors: `cv_folds.csv`; external flights: `cv_external.csv`.")
    (HERE / "cv_summary.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    print("\n".join(md))


if __name__ == "__main__":
    main()
