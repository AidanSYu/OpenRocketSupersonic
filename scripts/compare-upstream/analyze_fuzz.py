#!/usr/bin/env python3
"""Compare fuzz-campaign outputs of OpenRocket Plus and stock OpenRocket 24.12.

usage: compare_fuzz.py <orp-dir> <stock-dir> [out.txt]
Each dir holds fuzz-rockets.csv, fuzz-findings.csv, fuzz-continuity-raw.csv (tab separated).
"""
import csv, sys, collections

csv.field_size_limit(10**9)
BINS = [0.01, 0.05, 0.3, 0.8, 0.95, 1.05, 1.2, 1.5, 2.0, 3.0, 5.0, 8.0, 10.01]
Q = ["CD", "CNa", "xCP", "Cmq"]


def read(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f, delimiter="\t"))


def binlabel(m):
    for lo, hi in zip(BINS, BINS[1:]):
        if lo <= m < hi:
            return f"[{lo:g},{hi:g})"
    return "other"


def load(d):
    rockets = read(f"{d}/fuzz-rockets.csv")
    raw = read(f"{d}/fuzz-continuity-raw.csv")
    findings = read(f"{d}/fuzz-findings.csv")
    return rockets, raw, findings


def stats(rockets, raw, findings):
    s = collections.OrderedDict()
    n = len(rockets)
    s["rockets"] = n
    s["crashes (rocket aborted)"] = sum(1 for r in rockets if r["crash"])
    counts = []
    for r in rockets:
        c = {}
        for item in filter(None, r["counts"].split(";")):
            k, v = item.rsplit("=", 1)
            c[k] = int(v)
        counts.append(c)

    def rockets_with(pred):
        return sum(1 for c in counts if any(pred(k) for k in c))

    def points(pred):
        return sum(v for c in counts for k, v in c.items() if pred(k))

    for label, pred in [
        ("exception", lambda k: k.startswith("exception|")),
        ("non-finite output", lambda k: k == "nonfinite|output"),
        ("clamped by sanitiser (ORP only)", lambda k: k == "clamped|sanitizer"),
        ("CD<=0", lambda k: k.startswith("CD<=0")),
        ("sign CNa<0 (alpha 0-20)", lambda k: k == "sign|CNa<0"),
        ("sign CN<0 (0<alpha<90)", lambda k: k == "sign|CN<0"),
        ("sign Cmq>0", lambda k: k == "sign|Cmq>0"),
        ("CP bounds (xCP outside -0.25L..1.25L, CNa>=1)", lambda k: k.startswith("CPbounds")),
        ("monotonic CN(alpha) decreasing", lambda k: k == "monotonic|CN(alpha) decreasing"),
        ("monotonic CD(alpha) decreasing", lambda k: k == "monotonic|CD(alpha) decreasing"),
        ("monotonic CNa(M10)>1.1 CNa(M2)", lambda k: k == "monotonic|CNa(M10)>CNa(M2)"),
        ("determinism (any)", lambda k: k.startswith("determinism|")),
    ]:
        s[f"{label}: rockets"] = rockets_with(pred)
        s[f"{label}: points"] = points(pred)
    for i, q in enumerate(Q):
        s[f"continuity {q} STEP"] = sum(int(r[f"step{q}"]) for r in rockets)
        s[f"continuity {q} STEEP"] = sum(int(r[f"steep{q}"]) for r in rockets)
        s[f"rockets with >=1 STEP in {q}"] = sum(1 for r in rockets if int(r[f"step{q}"]) > 0)
        s[f"rockets with >=1 STEEP in {q}"] = sum(1 for r in rockets if int(r[f"steep{q}"]) > 0)
    s["rockets with >=1 STEP in CD, CNa or xCP"] = sum(
        1 for r in rockets if int(r["stepCD"]) + int(r["stepCNa"]) + int(r["stepxCP"]) > 0)
    s["rockets with >=1 STEP (any quantity)"] = sum(
        1 for r in rockets if sum(int(r[f"step{q}"]) for q in Q) > 0)
    s["rockets with substitution"] = sum(1 for r in rockets if r["substitutions"])
    evals = sum(int(r["evals"]) for r in rockets)
    cpu = sum(float(r["cpuSeconds"]) for r in rockets)
    ecpu = sum(float(r["evalCpuSeconds"]) for r in rockets)
    s["evaluations"] = evals
    s["evaluations per eval-CPU second"] = round(evals / ecpu) if ecpu else 0
    s["eval CPU s per rocket (mean)"] = round(ecpu / n, 3)
    s["total CPU s per rocket incl. attribution (mean)"] = round(cpu / n, 3)
    s["wall s per rocket (mean, per thread)"] = round(sum(float(r["seconds"]) for r in rockets) / n, 3)
    return s


def clusters(raw):
    out = {}
    for q in Q:
        for kind in ("STEP", "STEEP"):
            c = collections.Counter()
            rk = collections.defaultdict(set)
            for r in raw:
                if r["quantity"] == q and r["kind"] == kind:
                    b = binlabel(float(r["machA"]))
                    c[b] += 1
                    rk[b].add(r["seed"])
            out[(q, kind)] = (c, rk)
    return out


def top_mach(raw, q, kind, k=12):
    c = collections.Counter()
    for r in raw:
        if r["quantity"] == q and r["kind"] == kind:
            c[round(float(r["machA"]), 3)] += 1
    return c.most_common(k)


def main():
    od, sd = sys.argv[1], sys.argv[2]
    out = open(sys.argv[3], "w") if len(sys.argv) > 3 else sys.stdout
    o = load(od)
    st = load(sd)
    so, ss = stats(*o), stats(*st)
    print(f"{'metric':60s} {'ORP':>12s} {'stock 24.12':>12s}", file=out)
    for k in so:
        print(f"{k:60s} {so[k]!s:>12s} {ss[k]!s:>12s}", file=out)
    print(file=out)
    for name, (rockets, raw, findings) in (("ORP", o), ("stock", st)):
        print(f"== {name}: continuity findings by Mach bin (machA), points / rockets", file=out)
        cl = clusters(raw)
        for (q, kind), (c, rk) in cl.items():
            if not c:
                continue
            parts = [f"{b}:{c[b]}/{len(rk[b])}" for b in sorted(c, key=lambda x: float(x[1:].split(',')[0]))]
            print(f"  {q:4s} {kind:5s} " + "  ".join(parts), file=out)
        for q in Q:
            for kind in ("STEP",):
                tm = top_mach(raw, q, kind)
                if tm:
                    print(f"  most frequent {q} {kind} Mach: " + ", ".join(f"{m}x{n}" for m, n in tm), file=out)
        # component attribution of compressed continuity STEP findings
        comp = collections.Counter()
        for f in findings:
            if f["check"] == "continuity" and f["kind"] == "STEP":
                comp[(f["quantity"], f["component"], f["subpart"])] += 1
        print("  attribution of (top-12-per-rocket) STEP findings:", file=out)
        for (q, c, sp), n in comp.most_common(25):
            print(f"    {q:4s} {c:40s} {sp:8s} {n}", file=out)
        exc = collections.Counter()
        for f in findings:
            if f["check"] in ("exception", "nonfinite", "CD<=0", "CPbounds", "sign", "determinism", "clamped"):
                exc[(f["check"], f["quantity"][:80])] += 1
        print("  rockets per (check, quantity):", file=out)
        for (c, q), n in exc.most_common(30):
            print(f"    {c:12s} {q:80s} {n}", file=out)
        print(file=out)
    # per-rocket comparison
    ro = {r["seed"]: r for r in o[0]}
    rs = {r["seed"]: r for r in st[0]}
    common = sorted(set(ro) & set(rs))
    def nstep(r, qs): return sum(int(r[f"step{q}"]) for q in qs)
    for qs in (["CD"], ["CNa"], ["xCP"], ["CD", "CNa", "xCP"]):
        orp_only = [s for s in common if nstep(ro[s], qs) > 0 and nstep(rs[s], qs) == 0]
        stock_only = [s for s in common if nstep(rs[s], qs) > 0 and nstep(ro[s], qs) == 0]
        both = [s for s in common if nstep(rs[s], qs) > 0 and nstep(ro[s], qs) > 0]
        print(f"STEP in {'+'.join(qs)}: ORP-only rockets {len(orp_only)}, stock-only {len(stock_only)}, both {len(both)}"
              + (f"; ORP-only seeds e.g. {orp_only[:10]}" if orp_only else ""), file=out)
        more = [s for s in common if nstep(ro[s], qs) > nstep(rs[s], qs)]
        print(f"   rockets where ORP has more STEP points than stock: {len(more)}", file=out)
    subst = [s for s in common if rs[s]["substitutions"]]
    print(f"stock substitution rockets: {len(subst)}", file=out)


main()
