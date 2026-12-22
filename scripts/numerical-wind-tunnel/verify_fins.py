"""Verification against exact 2-D and linear-theory results."""
import sys, time
import numpy as np
import euler_fin as ef
dev = sys.argv[1]; t = time.time()
# large unswept thin wing on a large body: inboard strip ~ 2-D. Drag of a double wedge, linear: 4 (t/c)^2/beta (tip loss-free for symmetric thickness: exact for a rectangular wing)
F = [ef.Fin(4.0, 1.0, 1.0, s, 0.0, 0.04, N=4) for s in (2.0,) for _ in range(4)]
M = [1.5, 2.0, 3.0, 4.0]
v, d, it = ef.solve(F, M, device=dev)
for f, m, a in zip(F, M, v[:, 0]):
    print(f"rect dw 4% M={m}: CD={a:.6f} linear={4*0.04**2/np.sqrt(m*m-1):.6f} ratio {a/(4*0.04**2/np.sqrt(m*m-1)):.3f}")
print("it", it, "drift", d.max(), f"{time.time()-t:.1f}s"); t = time.time()
# lift: rectangular flat plate CLa = 4/beta (1 - 1/(2 beta AR)) with AR of the wing pair; small body
F = [ef.Fin(0.1, 1.0, 1.0, 1.5, 0.0, 0.0) for _ in range(4)]
al = np.radians(1.0)
v, d, it = ef.solve(F, M, alpha=al, device=dev, nk=32)
for m, a in zip(M, v):
    b = np.sqrt(m * m - 1); AR = 3.0
    print(f"rect plate M={m}: CNa={a[0]/al:.4f} linear(no body)={4/b*(1-1/(2*b*AR)):.4f} body {a[1]/al:+.4f} xcp {a[2]:.3f}")
print("it", it, "drift", d.max(), f"{time.time()-t:.1f}s")
