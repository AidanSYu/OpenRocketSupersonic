"""Grid refinement of the fin solver; reference = 2-D shock-expansion (exact) inboard strip and linear theory."""
import sys, time
import numpy as np
import euler_fin as ef
dev = sys.argv[1]; M = [2.0, 3.0, 4.0]
for ni, nj, nk in ((96, 40, 28), (128, 52, 36), (192, 78, 48)):
    t = time.time()
    v, d, it = ef.solve([ef.Fin(4.0, 1, 1, 2.0, 0, 0.04)] * 3, M, device=dev, ni=ni, nj=nj, nk=nk, iters=5000)
    w, d2, it2 = ef.solve([ef.Fin(0.1, 1, 1, 1.5, 0, 0.0)] * 3, M, alpha=np.radians(1), device=dev, ni=ni, nj=nj, nk=int(nk * 4 / 3) // 2 * 2, iters=5000)
    b = np.sqrt(np.array(M) ** 2 - 1)
    print(ni, nj, nk, "CD/linear", np.round(v[:, 0] / (4 * .0016 / b), 3), "CNa/linear", np.round(w[:, 0] / np.radians(1) / (4 / b * (1 - 1 / (6 * b))), 3),
          "body", np.round(w[:, 1] / np.radians(1), 3), "it", it, it2, f"{time.time()-t:.1f}s", flush=True)
