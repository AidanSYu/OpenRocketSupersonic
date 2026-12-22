"""Nose pressure-drag matrix. usage: run_noses.py <device> <low|high|a52h28> <out.csv> [ni nj]"""
import sys, time, csv
import numpy as np
import euler_body as eb

SHAPES = ([("cone", None)] + [("ogive", p) for p in (0.25, 0.5, 0.75, 1.0)] + [("haack", p) for p in (0.0, 1 / 6, 1 / 3)]
          + [("power", p) for p in (0.1, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875)] + [("parabolic", p) for p in (0.25, 0.5, 0.75, 1.0)]
          + [("ellipsoid", None)])
FIN = [0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0]
LOW = [0.8, 0.9, 0.95, 1.0, 1.025, 1.05, 1.1, 1.2]
HIGH = [1.3, 1.4, 1.5, 1.75, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0]
dev, which, out = sys.argv[1:4]
ni, nj = (int(v) for v in sys.argv[4:6]) if len(sys.argv) > 5 else (160, 80)
if which == "a52h28":
    sh = [("cone", None, 3.0), ("power", 0.5, 3.0), ("power", 0.25, 3.0), ("haack", 0.0, 3.0), ("ogive", None, 2.93)]
    cases = [(s, p, f, m) for s, p, f in sh for m in (1.24, 1.44, 1.99, 2.86, 3.06, 3.67)]
else:
    cases = [(s, p, f, m) for m in (LOW if which == "low" else HIGH) for s, p in SHAPES for f in FIN]
low = which == "low"
nb = 48
w = csv.writer(open(out, "w", newline="")); w.writerow("shape param fineness mach cd drift spread iters".split())
t0 = time.time(); bad = 0
for k in range(0, len(cases), nb):
    c = cases[k:k + nb]
    t = time.time()
    res = eb.solve([eb.body_profile(s, f, p, cyl=24.0 if m < 1.25 else 3.0) for s, p, f, m in c], [m for *_, m in c],
                   ni=ni, nj=nj, device=dev, iters=16000 if low else 7000, check=1000 if low else 500,
                   tol=1e-4 if low else 3e-5, d1=0.03 if low else 0.02)
    for (s, p, f, m), r in zip(c, res):
        cd = eb.drag(r, x1=2 * f); bad += r["drift"] > 1e-3
        w.writerow([s, "" if p is None else round(p, 4), f, m, f"{cd:.6f}", f"{r['drift']:.1e}", f"{r['spread']:.1e}", r["it"]])
    print(f"{k+len(c)}/{len(cases)} it={res[0]['it']} {time.time()-t:.1f}s maxdrift={max(r['drift'] for r in res):.1e}", flush=True)
print(f"total {time.time()-t0:.0f}s, unconverged {bad}")
