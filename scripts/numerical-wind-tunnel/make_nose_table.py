"""Builds the nose wave-drag table shipped with the program from the run_noses.py output.
usage: make_nose_table.py low.csv high.csv <raw copy .csv> <resource .csv>"""
import csv, sys
import numpy as np
from verify_cones import tm_cp

rows = [r for p in sys.argv[1:3] for r in csv.DictReader(open(p))]
FAMILY = ["cone", "ogive", "haack", "power", "parabolic", "ellipsoid"]
D = {(r["shape"], r["param"] or "0", float(r["fineness"]), float(r["mach"])): float(r["cd"]) for r in rows}
F = sorted({k[2] for k in D}); M = sorted({k[3] for k in D})
with open(sys.argv[3], "w", newline="") as f:
    w = csv.DictWriter(f, rows[0].keys()); w.writeheader(); w.writerows(rows)
S = sorted({k[:2] for k in D}, key=lambda s: (FAMILY.index(s[0]), float(s[1])))
fix = 0
with open(sys.argv[4], "w") as o:
    o.write("# Pressure drag of nose cones on their base area, zero incidence, gamma 1.4: Euler solutions of\n"
            "# scripts/numerical-wind-tunnel (run_noses.py, make_nose_table.py). Attached cones: Taylor-Maccoll.\n"
            "# family,shape parameter,fineness,then one value per Mach number\n")
    o.write("mach,,," + ",".join(f"{m:g}" for m in M) + "\n")
    for s in S:
        for f in F:
            v = np.array([D[s[0], s[1], f, m] for m in M])
            if s[0] == "cone":
                for i, m in enumerate(M):
                    if m >= 1.3:
                        try:
                            e = tm_cp(m, np.arctan(0.5 / f))
                            if abs(v[i] / e - 1) < 0.03: v[i] = e; fix += 1
                        except (StopIteration, ValueError): pass
            o.write(f"{s[0]},{s[1]},{f:g}," + ",".join(f"{max(x, 1e-4):.5f}" for x in v) + "\n")
print(len(S), "shapes", len(F), "fineness", len(M), "Mach; cones replaced by Taylor-Maccoll:", fix)
