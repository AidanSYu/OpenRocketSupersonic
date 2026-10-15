#!/usr/bin/env python3
"""Merge the flight CSVs the comparison harness wrote for each program and print the statistics.

    analyze_flights.py --orp DIR --stock DIR [--forkpoint DIR] [--out DIR]

Each DIR is a harness output directory (core/build/test-output/compare-upstream/<variant>/).
Writes upstream_comparison_{simvreal,rasaero_published,sounding,timing}_2026_10_15.csv to --out
and prints the summary tables (Markdown) used in docs/comparison-with-openrocket-24.12.md.
"""
import argparse
import csv
import os
import statistics

DATE = "2026_10_15"


def rows(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def num(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return None


def err(x):
    """Signed error in percent, from the compared apogee and the record (more digits than err_pct)."""
    c, real = num(x.get("compared_apogee_ft")), num(x.get("real_apogee_ft"))
    if c is None or real is None:
        return None
    return 100.0 * (c - real) / real


def stats(errs):
    errs = [e for e in errs if e is not None]
    n = len(errs)
    if n == 0:
        return dict(n=0, mae=float("nan"), mean=float("nan"), w10=float("nan"), w5=float("nan"))
    return dict(n=n, mae=sum(abs(e) for e in errs) / n, mean=sum(errs) / n,
                w10=100.0 * sum(abs(e) < 10 for e in errs) / n, w5=100.0 * sum(abs(e) < 5 for e in errs) / n)


def fmt_stats(label, s):
    return f"| {label} | {s['n']} | {s['mae']:.2f}% | {s['mean']:+.2f}% | {s['w10']:.1f}% | {s['w5']:.1f}% |"


HEADER = "| Program | n | Mean abs. error | Signed mean | Within 10% | Within 5% |\n|---|---|---|---|---|---|"


def by(rs, key):
    return {r[key]: r for r in rs}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--orp", required=True)
    ap.add_argument("--stock", required=True)
    ap.add_argument("--forkpoint")
    ap.add_argument("--out", default=".")
    a = ap.parse_args()
    progs = [("ORP", a.orp), ("Stock 24.12", a.stock)]
    if a.forkpoint:
        progs.append(("Stock fork point", a.forkpoint))
    os.makedirs(a.out, exist_ok=True)

    # ------------------------------------------------------------------ SimVReal
    data = {}
    for label, d in progs:
        for mode in ("bench", "defaults"):
            data[(label, mode)] = by(rows(os.path.join(d, f"simvreal_{mode}.csv")), "rocket")
    base = rows(os.path.join(a.orp, "simvreal_bench.csv"))
    out = os.path.join(a.out, f"upstream_comparison_simvreal_{DATE}.csv")
    cols = ["rocket", "record", "set_2026_05_01", "real_apogee_ft", "rasaero2_cdx1_ft", "rasaero2_err_pct"]
    for label, _ in progs:
        tag = label.lower().replace(" ", "_").replace(".", "")
        for mode in ("bench", "defaults"):
            cols += [f"{tag}_{mode}_compared_ft", f"{tag}_{mode}_err_pct", f"{tag}_{mode}_status"]
        cols += [f"{tag}_bench_max_mach"]
    cols += ["stock_24_12_import_warnings"]
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for b in base:
            r = [b["rocket"], b["record"], b["dev_lock"], b["real_apogee_ft"], b["rasaero2_cdx1_ft"], b["rasaero2_err_pct"]]
            for label, _ in progs:
                for mode in ("bench", "defaults"):
                    x = data[(label, mode)][b["rocket"]]
                    r += [x["compared_apogee_ft"], x["err_pct"], x["status"]]
                r += [data[(label, "bench")][b["rocket"]]["max_mach"]]
            r += [data[("Stock 24.12", "bench")][b["rocket"]]["import_warning_text"]]
            w.writerow(r)
    print(f"wrote {out}\n")

    names = sorted(b["rocket"] for b in base)
    train = set(names[: len(names) // 2])
    subsets = [("all 24", lambda b: True),
               ("alphabetical train (first 12 names)", lambda b: b["rocket"] in train),
               ("alphabetical held-out", lambda b: b["rocket"] not in train),
               ("2026-05-01 development lock (9)", lambda b: b["dev_lock"] == "dev-lock"),
               ("2026-05-01 prospective hold-out (15)", lambda b: b["dev_lock"] == "holdout"),
               ("subsonic (ORP max Mach < 1)", lambda b: num(b["max_mach"]) < 1),
               ("supersonic (ORP max Mach >= 1)", lambda b: num(b["max_mach"]) >= 1)]
    print("## SimVReal (24 flights)\n")
    for sname, pred in subsets:
        sel = [b for b in base if pred(b)]
        print(f"### {sname}\n\n{HEADER}")
        print(fmt_stats("RASAero II (CDX1-embedded)", stats([num(b["rasaero2_err_pct"]) for b in sel])))
        for label, _ in progs:
            for mode in ("bench", "defaults"):
                print(fmt_stats(f"{label}, {mode}", stats([err(data[(label, mode)][b['rocket']]) for b in sel])))
        print()

    # ------------------------------------------------------------------ published table
    pdata = {}
    for label, d in progs:
        for mode in ("bench", "defaults"):
            pdata[(label, mode)] = by(rows(os.path.join(d, f"published_{mode}.csv")), "idx")
    pbase = rows(os.path.join(a.orp, "published_bench.csv"))
    out = os.path.join(a.out, f"upstream_comparison_rasaero_published_{DATE}.csv")
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        c = ["idx", "flight", "set", "record", "real_apogee_ft", "rasaero_published_ft", "rasaero_published_err_pct"]
        for label, _ in progs:
            tag = label.lower().replace(" ", "_").replace(".", "")
            for mode in ("bench", "defaults"):
                c += [f"{tag}_{mode}_compared_ft", f"{tag}_{mode}_err_pct", f"{tag}_{mode}_status"]
        w.writerow(c)
        for b in pbase:
            r = [b["idx"], b["flight"], b["set"], b["record"], b["real_apogee_ft"], b["rasaero_published_ft"],
                 b["rasaero_published_err_pct"]]
            for label, _ in progs:
                for mode in ("bench", "defaults"):
                    x = pdata[(label, mode)][b["idx"]]
                    r += [x["compared_apogee_ft"], x["err_pct"], x["status"]]
            w.writerow(r)
    print(f"wrote {out}\n")
    modelled = [b for b in pbase if b["err_pct"]]
    psub = [("all modelled (31)", lambda b: True),
            ("overlap with SimVReal", lambda b: b["set"] == "overlap"),
            ("new (not in SimVReal)", lambda b: b["set"] == "new"),
            ("modelled, excluding MESOS", lambda b: not b["flight"].startswith("MESOS"))]
    print("## RASAero published table\n")
    for sname, pred in psub:
        sel = [b for b in modelled if pred(b)]
        print(f"### {sname}\n\n{HEADER}")
        print(fmt_stats("RASAero II (published)", stats([num(b["rasaero_published_err_pct"]) for b in sel])))
        for label, _ in progs:
            for mode in ("bench", "defaults"):
                print(fmt_stats(f"{label}, {mode}", stats([err(pdata[(label, mode)][b['idx']]) for b in sel])))
        print()
    print("### MESOS\n")
    for b in pbase:
        if b["flight"].startswith("MESOS"):
            print(f"real {b['real_apogee_ft']} ft, RASAero published {b['rasaero_published_ft']} ft "
                  f"({float(b['rasaero_published_err_pct']):+.2f}%)")
            for label, _ in progs:
                for mode in ("bench", "defaults"):
                    x = pdata[(label, mode)][b["idx"]]
                    print(f"  {label} {mode}: {x['compared_apogee_ft']} ft ({x['err_pct']}%), max Mach {x['max_mach']}, {x['status']}")
    print()

    # ------------------------------------------------------------------ sounding
    sdata = {}
    for label, d in progs:
        for mode in ("bench", "defaults"):
            sdata[(label, mode)] = by(rows(os.path.join(d, f"sounding_{mode}.csv")), "vehicle")
    sbase = rows(os.path.join(a.orp, "sounding_bench.csv"))
    out = os.path.join(a.out, f"upstream_comparison_sounding_{DATE}.csv")
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        c = ["set", "vehicle", "ork", "calculated_reference", "real_apogee_ft"]
        for label, _ in progs:
            tag = label.lower().replace(" ", "_").replace(".", "")
            for mode in ("bench", "defaults"):
                c += [f"{tag}_{mode}_apogee_ft", f"{tag}_{mode}_err_pct", f"{tag}_{mode}_status"]
            c += [f"{tag}_bench_max_mach"]
        w.writerow(c)
        for b in sbase:
            r = [b["set"], b["vehicle"], b["ork"], b["calculated_reference"], b["real_apogee_ft"]]
            for label, _ in progs:
                for mode in ("bench", "defaults"):
                    x = sdata[(label, mode)][b["vehicle"]]
                    r += [x["compared_apogee_ft"], x["err_pct"], x["status"]]
                r += [sdata[(label, "bench")][b["vehicle"]]["max_mach"]]
            w.writerow(r)
    print(f"wrote {out}\n")
    print("## Sounding rockets (scored flights; calculated references excluded)\n")
    for sname, pred in [("sounding set (7)", lambda b: b["set"] == "sounding"),
                        ("historical solids (12 scored)", lambda b: b["set"] == "historical" and b["calculated_reference"] == "false")]:
        sel = [b for b in sbase if pred(b)]
        print(f"### {sname}\n\n{HEADER}")
        for label, _ in progs:
            for mode in ("bench", "defaults"):
                print(fmt_stats(f"{label}, {mode}", stats([err(sdata[(label, mode)][b['vehicle']]) for b in sel])))
        print()

    # ------------------------------------------------------------------ timing
    out = os.path.join(a.out, f"upstream_comparison_timing_{DATE}.csv")
    tim = {label: rows(os.path.join(d, "timing_simvreal.csv")) for label, d in progs}
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["program", "pass", "rocket", "wall_s", "geometric_apogee_ft", "max_mach", "status"])
        for label, rs in tim.items():
            for r in rs:
                w.writerow([label, r["pass"], r["rocket"], r["wall_s"], r["geometric_apogee_ft"], r["max_mach"], r["status"]])
    print(f"wrote {out}\n")
    print("## Wall time, SimVReal corpus, one flight at a time (passes after the first)\n")
    print("| Program | passes | total per pass (s) | median per flight (s) | median per flight, flights both end normally (s) |")
    print("|---|---|---|---|---|")
    okboth = None
    for label, rs in tim.items():
        ok = {r["rocket"] for r in rs if r["status"] == "ok"}
        okboth = ok if okboth is None else okboth & ok
    for label, rs in tim.items():
        later = [r for r in rs if r["pass"] != "1"]
        passes = sorted({r["pass"] for r in later})
        totals = [sum(float(r["wall_s"]) for r in later if r["pass"] == p) for p in passes]
        per = {}
        for r in later:
            per.setdefault(r["rocket"], []).append(float(r["wall_s"]))
        med = statistics.median(statistics.median(v) for v in per.values())
        med_ok = statistics.median(statistics.median(v) for k, v in per.items() if k in okboth)
        print(f"| {label} | {len(passes)} | {statistics.median(totals):.2f} | {med:.4f} | {med_ok:.4f} |")
    print()


if __name__ == "__main__":
    main()
