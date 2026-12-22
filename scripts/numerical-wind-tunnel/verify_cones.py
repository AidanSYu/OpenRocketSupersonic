"""Verification: cone surface pressure against an independent Taylor-Maccoll integration."""
import time, sys
import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import brentq
import euler_body as eb


def tm_cp(M, thc, g=1.4):
    """Surface Cp of a cone of half-angle thc (rad), weak solution."""
    def cone(beta):
        Mn = M * np.sin(beta)
        d = np.arctan(2 / np.tan(beta) * (Mn ** 2 - 1) / (M * M * (g + np.cos(2 * beta)) + 2))
        Mn2 = np.sqrt((1 + 0.2 * Mn ** 2) / (g * Mn ** 2 - 0.2)); M2 = Mn2 / np.sin(beta - d)
        V = (2 / ((g - 1) * M2 ** 2) + 1) ** -0.5
        def f(t, y):
            a = 0.2 * (1 - y[0] ** 2 - y[1] ** 2)
            return [y[1], (y[1] ** 2 * y[0] - a * (2 * y[0] + y[1] / np.tan(t))) / (a - y[1] ** 2)]
        ev = lambda t, y: y[1]; ev.terminal = True
        s = solve_ivp(f, [beta, 1e-4], [V * np.cos(beta - d), -V * np.sin(beta - d)], events=ev, rtol=1e-9, atol=1e-11)
        Vc = s.y[0, -1]
        p02 = ((2.4 * Mn ** 2) / (0.4 * Mn ** 2 + 2)) ** 3.5 * (2.4 / (2.8 * Mn ** 2 - 0.4)) ** 2.5
        pc = p02 * (1 - Vc ** 2) ** 3.5 * (1 + 0.2 * M * M) ** 3.5
        return s.t[-1], (pc - 1) / (0.7 * M * M)
    bs = np.linspace(np.arcsin(1 / M) + 1e-4, 1.2, 60)
    th = [cone(b)[0] for b in bs]
    k = next(i for i in range(60) if th[i] > thc)
    b = brentq(lambda b: cone(b)[0] - thc, bs[k - 1], bs[k])
    return cone(b)[1]


if __name__ == "__main__":
    dev = sys.argv[1] if len(sys.argv) > 1 else None
    ni, nj = (int(v) for v in sys.argv[2:4]) if len(sys.argv) > 3 else (192, 96)
    cases = [(f, m) for f in (2.0, 3.0, 5.0) for m in (1.3, 1.5, 2.0, 3.0, 5.0, 8.0) if not (f == 2.0 and m == 1.3)]
    t = time.time()
    out = eb.solve([eb.body_profile("cone", f) for f, _ in cases], [m for _, m in cases], ni=ni, nj=nj, device=dev, iters=6000)
    dt = time.time() - t
    err = []
    for (f, m), o in zip(cases, out):
        ex = tm_cp(m, np.arctan(0.5 / f)); cd = eb.drag(o, x1=2 * f)
        err.append(cd / ex - 1)
        print(f"f={f} M={m}: CD={cd:.5f} exact={ex:.5f} err={100*(cd/ex-1):+.2f}% drift={o['drift']:.1e}")
    print(f"mean|err| {100*np.mean(np.abs(err)):.2f}%  iters {out[0]['it']}  {dt:.1f} s")
