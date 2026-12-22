"""Held-out check of the boattail table: 48 random bodies off its grid, with other noses and cylinder lengths.
usage: verify_boattails.py <device> <out.csv>"""
import sys, csv
import numpy as np
import euler_body as eb
rng = np.random.default_rng(7); w = csv.writer(open(sys.argv[2], "w", newline="")); C = []
for n in range(48):
    C.append((round(float(np.exp(rng.uniform(np.log(1.35), np.log(6)))), 3), round(rng.uniform(3, 14), 2), round(rng.uniform(.4, .95), 3), round(rng.uniform(0, 1), 3),
              ("ogive", "cone")[n % 2], round(rng.uniform(3, 6), 2), round(float(np.exp(rng.uniform(0, np.log(30)))), 2)))


def profile(t, d, a, nose, f, cyl):
    x, r, L, c = eb.body_profile(nose, f, 1.0, cyl=cyl, tail=((1 - d) / np.tan(np.radians(t)), d))
    s = np.linspace(0, 1, 401)[1:-1]; x0, x1 = c[1:]; i = np.searchsorted(x, x0, "right")
    return np.insert(x, i, x0 + s * (x1 - x0)), np.insert(r, i, 1 - (1 - d) * (a * s + (1 - a) * s * s)), L, c


P = [profile(*q[1:]) for q in C]
for q, s, p in zip(C, eb.solve(P, [q[0] for q in C], ni=288, nj=88, device=sys.argv[1], iters=6000), P):
    x0, x1 = p[3][1:]; xm = .5 * (s["x"][1:] + s["x"][:-1]); I = (xm > x0) & (xm < x1)
    w.writerow([*q, f"{(s['cp'][:, 0] * np.diff(s['r'] ** 2))[I].sum():.6f}", f"{s['drift']:.1e}"])
