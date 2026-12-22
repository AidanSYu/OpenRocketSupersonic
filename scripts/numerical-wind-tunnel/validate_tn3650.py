"""60 deg delta wings of NACA TN 3650 (two panels, 200 sq in exposed, on a 5 in body)."""
import sys, csv
import numpy as np
import euler_fin as ef
MACH = [1.2, 1.3, 1.4, 1.5, 1.6]
DATA = {(0.5, 0.06): [.0144, .0135, .0145, .0157, .0170], (0.2, 0.06): [.0104, .0119, .0137, .0147, .0161],
        (0.8, 0.06): [.0250, .0206, .0191, .0201, .0198], (0.5, 0.03): [.0067, .0049, .0045, .0056, .0063]}
cr = np.sqrt(200 * np.tan(np.radians(60))); b = cr / np.tan(np.radians(60))
ni, nj, nk = (int(v) for v in sys.argv[2:5]) if len(sys.argv) > 4 else (128, 56, 40)
c = [(k, i) for k in DATA for i in range(5)]
F = [ef.Fin(2.5, cr, 0.0, b, cr * 0.96, k[1] * cr, a1=k[0], a2=1 - k[0], t_over_c=True, N=2) for k, i in c]
v, d, it = ef.solve(F, [MACH[i] for k, i in c], device=sys.argv[1], ni=ni, nj=nj, nk=nk, iters=5000)
e = []
for (k, i), a in zip(c, v[:, 0]):
    m = DATA[k][i]; e.append(a / m - 1); print(k, MACH[i], f"cfd {a:.4f} measured {m:.4f} {100*(a/m-1):+.0f}%")
print(f"MAE {100*np.mean(np.abs(e)):.1f}% bias {100*np.mean(e):+.1f}% it {it} drift {d.max():.1e}")
