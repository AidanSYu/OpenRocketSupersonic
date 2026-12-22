"""Curved boattails behind an ogive-cylinder: r = 1 - (1 - db) (a s + (1 - a) s^2), s = 0..1 along the boattail;
a = initial slope / mean slope (1 a cone, 0 a parabola tangent to the cylinder), theta the mean angle.
usage: run_curved_boattails.py <device> <out.csv> [a ...]"""
import sys, csv, time
import numpy as np
import euler_body as eb
A = [float(a) for a in sys.argv[3:]] or [0.0, 0.5]
C = [(m, t, d, a) for a in A for m in (1.3, 1.5, 1.75, 2.0, 2.5, 3.0, 4.0, 5.0, 7.0, 10.0) for t in (2.5, 5.0, 7.5, 10.0, 15.0)
     for d in (0.95, 0.9, 0.8, 0.7, 0.6, 0.5, 0.35)]


def profile(t, d, a):
    x, r, L, c = eb.body_profile("ogive", 4.0, 1.0, cyl=10.0, tail=((1 - d) / np.tan(np.radians(t)), d))
    s = np.linspace(0, 1, 401)[1:-1]; x0, x1 = c[1:]; i = np.searchsorted(x, x0, "right")
    return np.insert(x, i, x0 + s * (x1 - x0)), np.insert(r, i, 1 - (1 - d) * (a * s + (1 - a) * s * s)), L, c


w = csv.writer(open(sys.argv[2], "w", newline="")); w.writerow(["mach", "theta", "db_D", "a", "cd_wave", "drift"]); t0 = time.time()
for k in range(0, len(C), 50):
    c = C[k:k + 50]; P = [profile(*q[1:]) for q in c]
    o = eb.solve(P, [q[0] for q in c], ni=224, nj=72, device=sys.argv[1], iters=5000)
    for q, s, p in zip(c, o, P):
        x0, x1 = p[3][1:]; xm = .5 * (s["x"][1:] + s["x"][:-1]); I = (xm > x0) & (xm < x1)
        w.writerow([*q, f"{(s['cp'][:, 0] * np.diff(s['r'] ** 2))[I].sum():.6f}", f"{s['drift']:.1e}"])
    print(k + len(c), f"{time.time()-t0:.0f}s", flush=True)
