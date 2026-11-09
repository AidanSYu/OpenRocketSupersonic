"""Compensating-error analysis: do the component biases explain the flight residuals?

A model whose integrated (flight) error is small while its components are biased may be right for
the wrong reasons: one biased term cancelling another. This script makes that check explicit.

1. Component biases. The signed mean error of every drag benchmark in the validation ledger
   (docs/validation/ledger.csv), grouped by the drag component it isolates: skin friction, body
   pressure drag, fin pressure drag, base drag, and whole-vehicle drag.
2. Elasticities. CorpusComponentSensitivityCampaignTest flies every flight with one component scaled
   by 1.10; e_k = ln(apogee_k / apogee_0) / ln(1.10) is the apogee elasticity to component k.
3. Propagation. If component k is biased by b_k (model / reference - 1), the flight's apogee error
   that this bias alone causes is about e_k * b_k (a drag that is too high lowers the apogee). The
   sum over components is the apogee error the measured component biases predict; it is compared,
   by Mach regime, with the actual signed apogee errors.

Run (the committed campaign output):
    python component_bias.py component_sensitivity.tsv

Writes component_bias_summary.md, component_biases.csv and flight_propagation.csv here.
"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
LEDGER = ROOT / "docs/validation/ledger.csv"
ROWS = ROOT / "docs/validation/rows.csv"

# Which component each drag benchmark isolates, and the Mach regime of its data.
# Rows fitted to their data (in-sample) are listed but kept out of the propagated bias.
COMPONENT_ROWS = {
    "friction": ["tn3391-cold-wall-friction", "rm10-report1160-body-friction"],
    "bodyPressure": ["rm10-report1160-body-pressure"],
    "finPressure": ["tn3650-delta-wing-drag", "report1238-delta-wave-drag", "rm-l55d13-delta-wave-drag",
                    "rm10-report1160-fin-increment"],
    "base": ["tn3393-turbulent-base", "rm10-report1160-body-base", "planar-base-love-fig5"],
}
VEHICLE_ROWS = ["basic-finner-cx0", "arcas-ca", "rm10-tn3320-fore-drag", "apache-coast-cd", "agard-b-transonic-drag",
                "grabow-hypersonic-cones"]
# Rows whose reference is the method's own source or a fit: shown, not propagated.
EXCLUDE_FROM_PROPAGATION = {"in-sample", "method-source"}
SUPERSONIC_FLIGHT_MACH = 1.5


def load_rows() -> dict[str, dict]:
    with ROWS.open(newline="", encoding="utf-8") as f:
        return {r["id"]: r for r in csv.DictReader(f)}


def load_ledger() -> dict[str, list[tuple[str, float, float]]]:
    out: dict[str, list] = {}
    with LEDGER.open(newline="", encoding="utf-8") as f:
        for p in csv.DictReader(f):
            out.setdefault(p["row"], []).append((p["label"], float(p["model"]), float(p["reference"])))
    return out


def signed_bias(points) -> tuple[float, float, int]:
    e = [m / r - 1 for _, m, r in points]
    mean = sum(e) / len(e)
    sd = math.sqrt(sum((x - mean) ** 2 for x in e) / (len(e) - 1)) if len(e) > 1 else float("nan")
    return mean, sd / math.sqrt(len(e)) if len(e) > 1 else float("nan"), len(e)


def bootstrap_mean_ci(values: list[float], n_boot: int = 20000, seed: int = 20261109) -> tuple[float, float]:
    import random
    rng = random.Random(seed)
    means = sorted(sum(rng.choice(values) for _ in values) / len(values) for _ in range(n_boot))
    return means[int(0.025 * n_boot)], means[int(0.975 * n_boot)]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sensitivity_tsv", type=Path)
    args = ap.parse_args()
    rows = load_rows()
    ledger = load_ledger()

    # 1. Component biases.
    comp_table = []
    comp_bias = {}
    for comp, ids in COMPONENT_ROWS.items():
        pooled = []
        for rid in ids:
            if rid not in ledger:
                continue
            m, se, n = signed_bias(ledger[rid])
            use = rows[rid]["independence"] not in EXCLUDE_FROM_PROPAGATION
            comp_table.append((comp, rid, rows[rid]["dataset"], rows[rid]["quantity"], n, m, se, use))
            if use:
                pooled.extend(mm / rr - 1 for _, mm, rr in ledger[rid])
        comp_bias[comp] = sum(pooled) / len(pooled) if pooled else 0.0
    vehicle_table = []
    for rid in VEHICLE_ROWS:
        if rid in ledger:
            m, se, n = signed_bias(ledger[rid])
            vehicle_table.append((rid, rows[rid]["dataset"], rows[rid]["quantity"], n, m, se, rows[rid]["independence"]))

    # 2. Elasticities.
    runs: dict[tuple[str, str], dict] = {}
    with args.sensitivity_tsv.open(newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f, delimiter="\t"):
            if r["status"] != "ok":
                raise SystemExit(f"run did not end normally: {r}")
            runs[(r["variant"], r["flight"])] = r
    flights = sorted({k[1] for k in runs})
    comps = list(COMPONENT_ROWS)
    prop = []
    for fl in flights:
        b = runs[("baseline", fl)]
        a0 = float(b["compared_ft"])
        err = 100 * (a0 - float(b["real_ft"])) / float(b["real_ft"])
        el = {c: math.log(float(runs[(c, fl)]["compared_ft"]) / a0) / math.log(1.10) for c in comps}
        predicted = 100 * sum(el[c] * comp_bias[c] for c in comps)
        prop.append({"flight": fl, "set": b["set"], "max_mach": float(b["max_mach"]), "err_pct": err,
                     **{f"e_{c}": el[c] for c in comps}, "predicted_from_components_pct": predicted,
                     "unexplained_pct": err - predicted})

    with (HERE / "component_biases.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["component", "row", "dataset", "quantity", "n", "signed_bias", "std_error", "propagated"])
        for t in comp_table:
            w.writerow([t[0], t[1], t[2], t[3], t[4], f"{t[5]:.4f}", f"{t[6]:.4f}", t[7]])
    with (HERE / "flight_propagation.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(prop[0]))
        w.writeheader()
        for p in prop:
            w.writerow({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in p.items()})

    # 3. Summary by regime.
    def regime(p):
        return "supersonic (peak M >= 1.5)" if p["max_mach"] >= SUPERSONIC_FLIGHT_MACH else "subsonic/transonic (peak M < 1.5)"

    md = ["# Component biases and the flight residuals", "",
          "Generated by `component_bias.py` from `docs/validation/ledger.csv` and the "
          "`CorpusComponentSensitivityCampaignTest` output. Signed bias = mean of (ORP / reference - 1).", "",
          "## 1. Drag components against wind-tunnel, range and flight data", "",
          "| Component | Benchmark | n | Signed bias | Std. error | Propagated |", "|---|---|---:|---:|---:|---|"]
    for t in comp_table:
        md.append(f"| {t[0]} | {t[2]}: {t[3]} | {t[4]} | {100 * t[5]:+.1f}% | {100 * t[6]:.1f}% | "
                  f"{'yes' if t[7] else 'no (' + rows[t[1]]['independence'] + ')'} |")
    md += ["", "Pooled bias used for propagation (independent rows only): "
           + ", ".join(f"{c} {100 * comp_bias[c]:+.1f}%" for c in comps) + ".", "",
           "Whole-vehicle drag benchmarks (not propagated; they mix all components):", "",
           "| Vehicle | Quantity | n | Signed bias | Std. error | Independence |", "|---|---|---:|---:|---:|---|"]
    for t in vehicle_table:
        md.append(f"| {t[1]} | {t[2]} | {t[3]} | {100 * t[4]:+.1f}% | {100 * t[5]:.1f}% | {t[6]} |")
    md += ["", "## 2. Apogee elasticity to each component (mean over flights)", "",
           "| Regime | n | friction | body pressure | fin pressure | base |", "|---|---:|---:|---:|---:|---:|"]
    for reg in sorted({regime(p) for p in prop}):
        ps = [p for p in prop if regime(p) == reg]
        md.append(f"| {reg} | {len(ps)} | " + " | ".join(f"{sum(p['e_' + c] for p in ps) / len(ps):+.3f}" for c in comps) + " |")
    md += ["", "## 3. Flight residuals against the error the component biases predict", "",
           "| Regime | n | Mean signed apogee error (95% CI) | Predicted from component biases | Unexplained (95% CI) |",
           "|---|---:|---|---:|---|"]
    for set_label, sel in [("24 corpus flights", lambda p: p["set"] == "overlap"),
                           ("6 external flights", lambda p: p["set"] == "new")]:
        for reg in sorted({regime(p) for p in prop}):
            ps = [p for p in prop if sel(p) and regime(p) == reg]
            if len(ps) < 2:
                continue
            err = [p["err_pct"] for p in ps]
            unex = [p["unexplained_pct"] for p in ps]
            lo, hi = bootstrap_mean_ci(err)
            ulo, uhi = bootstrap_mean_ci(unex)
            md.append(f"| {set_label}, {reg} | {len(ps)} | {sum(err) / len(err):+.1f}% ({lo:+.1f} to {hi:+.1f}) | "
                      f"{sum(p['predicted_from_components_pct'] for p in ps) / len(ps):+.1f}% | "
                      f"{sum(unex) / len(unex):+.1f}% ({ulo:+.1f} to {uhi:+.1f}) |")
    sup = sorted((p for p in prop if p["max_mach"] >= SUPERSONIC_FLIGHT_MACH), key=lambda p: -p["err_pct"])
    md += ["", "Supersonic flights one by one:", "",
           "| Flight | Peak M | Apogee error | Predicted from components | Unexplained |", "|---|---:|---:|---:|---:|"]
    for p in sup:
        md.append(f"| {p['flight']} | {p['max_mach']:.2f} | {p['err_pct']:+.1f}% | "
                  f"{p['predicted_from_components_pct']:+.1f}% | {p['unexplained_pct']:+.1f}% |")
    rest = [p["err_pct"] for p in sup if p["flight"] != "A-601"]
    if len(rest) >= 2:
        lo, hi = bootstrap_mean_ci(rest)
        md.append("")
        md.append(f"Without A-601 Kinsel (experimental motor known only from the flyer's test-stand curve; see "
                  f"SUPERSONIC_MODELING.md, Known limitations) the {len(rest)} supersonic flights average "
                  f"{sum(rest) / len(rest):+.1f}% (95% CI {lo:+.1f} to {hi:+.1f}).")
    md += ["", "Per-flight elasticities and predictions: `flight_propagation.csv`; per-benchmark biases: "
           "`component_biases.csv`.", ""]
    (HERE / "component_bias_summary.md").write_text("\n".join(md), encoding="utf-8")
    print("\n".join(md))


if __name__ == "__main__":
    main()
