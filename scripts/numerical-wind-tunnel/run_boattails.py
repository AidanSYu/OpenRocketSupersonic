"""Conical boattails behind an ogive-cylinder: surface pressure at the aft end and wave drag.
usage: run_boattails.py <device> <out.csv>"""
import sys, csv, time
import numpy as np
import euler_body as eb
TH = [2.5, 5.0, 7.5, 10.0, 15.0]; DB = [0.95, 0.9, 0.8, 0.7, 0.6, 0.5, 0.35]
MACH = [1.3, 1.5, 1.75, 2.0, 2.5, 3.0, 4.0, 5.0, 7.0, 10.0]
C = [(m, t, d) for m in MACH for t in TH for d in DB]
w = csv.writer(open(sys.argv[2], "w", newline="")); w.writerow(["mach", "theta", "db_D", "cp_end", "cd_wave", "drift"]); t0 = time.time()
for k in range(0, len(C), 50):
    c = C[k:k + 50]; P = [eb.body_profile("ogive", 4.0, 1.0, cyl=10.0, tail=((1 - d) / np.tan(np.radians(t)), d)) for m, t, d in c]
    o = eb.solve(P, [m for m, *_ in c], ni=224, nj=72, device=sys.argv[1], iters=5000)
    for (m, t, d), s, p in zip(c, o, P):
        x0, x1 = p[3][1:]; xm = .5 * (s["x"][1:] + s["x"][:-1]); I = np.where((xm > x0) & (xm < x1))[0]; cp = s["cp"][:, 0]
        # aft end by extrapolation from the interior: the last cells feel the sting corner
        n = max(3, len(I) // 4); J = I[-n - 2:-2] if len(I) > n + 4 else I[:-1] if len(I) > 2 else I
        ce = np.polyval(np.polyfit(xm[J], cp[J], 1), x1) if len(J) > 2 else cp[J].mean()
        w.writerow([m, t, d, f"{ce:.5f}", f"{(cp[I] * np.diff(s['r'] ** 2)[I]).sum():.6f}", f"{s['drift']:.1e}"])
    print(k + len(c), f"{time.time()-t0:.0f}s", flush=True)
