"""Batched 3-D Euler solver for fins on a cylindrical body (NVIDIA Warp).

Structured grid in (x, r, phi). x lines follow the swept leading edge, bevel lines and trailing edge.
Real fin thickness is built into the grid.

Drag mode (split = 0): one half-sector 0 <= phi <= pi/N between a fin and the symmetry plane.
Lift mode (split = nk/2): the half-space -pi/2..pi/2 with one horizontal fin at phi = 0, whose
planform is a slit in the grid; inflow and far field are the potential crossflow about the cylinder.

Units: rho_inf = a_inf = 1. Lengths are the caller's.
"""
import numpy as np
import warp as wp
from euler_body import vec5, recon

wp.config.quiet = True


class Fin:
    """Trapezoidal fin on a cylinder of radius R. Section: bevels a1, a2 (fractions of local chord)
    to maximum thickness t (length, constant over the span unless t_over_c), trailing-edge thickness te."""
    def __init__(self, R, cr, ct, span, sweep, t, a1=0.5, a2=0.5, te=0.0, t_over_c=False, N=4):
        self.R, self.cr, self.ct, self.span, self.sweep = R, cr, max(ct, 0.04 * cr), span, sweep
        self.t, self.a1, self.a2, self.te, self.toc, self.N = t, a1, a2, te, t_over_c, N

    @property
    def area(self): return 0.5 * (self.cr + self.ct) * self.span


def _cluster(n, d0, d1):
    """n+1 points on 0..1 with relative end densities (tanh-like via integrated density)."""
    s = np.linspace(0, 1, 2001)
    w = 1 + d0 * np.exp(-s / 0.12) + d1 * np.exp(-(1 - s) / 0.12)
    c = np.concatenate([[0], np.cumsum(0.5 * (w[1:] + w[:-1]) * np.diff(s))]); c /= c[-1]
    return np.interp(np.linspace(0, 1, n + 1), c, s)


def _geom(d0, L, n):
    """n+1 points on 0..L, first spacing d0, geometric growth."""
    if d0 * n >= L: return np.linspace(0, L, n + 1)
    lo, hi = 1 + 1e-9, 3.0
    for _ in range(80):
        g = 0.5 * (lo + hi)
        if d0 * (g ** n - 1) / (g - 1) > L: hi = g
        else: lo = g
    return d0 * (g ** np.arange(n + 1) - 1) / (g - 1)


def nodes(f, mach, ni, nj, nk, lift):
    """Node array (ni+1, nj+1, planes, 3), solid mask (ni, nj) of the fin planform, fin index ranges."""
    beta = np.sqrt(max(mach * mach - 1, 0.09))
    Rt = f.R + f.span
    total = max(f.cr, f.sweep + f.ct)
    # first cell off the fin: a Mach line must cross it within about 1% of the chord
    h0 = 0.008 * min(f.cr, 0.5 * (f.cr + f.ct)) / max(beta, 0.7) / f.R
    # radial: body to tip, tip to far field
    njf = int(nj * 0.62)
    rin = f.R + f.span * _cluster(njf, 1.0, 3.0)
    far = max(1.2 * total / beta, 1.5 * f.span) if mach > 1.15 else 6 * max(total, f.span)
    r = np.concatenate([rin, Rt + _geom(rin[-1] - rin[-2], far, nj - njf)[1:]])
    # chordwise segments
    seg = [0.0, f.a1, 1 - f.a2, 1.0]
    segs = [(seg[k], seg[k + 1]) for k in range(3) if seg[k + 1] - seg[k] > 1e-6]
    nup, ndn = int(ni * (0.14 if mach > 1.15 else 0.24)), int(ni * (0.16 if mach > 1.15 else 0.24))
    nc = ni - nup - ndn
    cnt = np.maximum(np.round(nc * (np.array([b - a for a, b in segs]) * 0.5 + 0.5 / len(segs))).astype(int), 6)
    cnt[-1] += nc - cnt.sum()
    eta = np.concatenate([[0.0]] + [a + (b - a) * _cluster(n, 1.5, 1.5)[1:] for (a, b), n in zip(segs, cnt)])
    up = 0.25 * f.cr if mach > 1.15 else 4 * total
    dn = 0.35 * f.cr if mach > 1.15 else 4 * total
    z = np.clip((r - f.R) / f.span, 0, 1)
    le = f.sweep * z; ch = f.cr + (f.ct - f.cr) * z
    X = np.zeros((ni + 1, nj + 1))
    x0, x1 = -up, max(total, f.cr) + dn
    d = eta[1] * ch
    for j in range(nj + 1):
        g = le[j] - _geom(eta[1] * ch[j], le[j] - x0, nup)[::-1]
        h = le[j] + ch[j] + _geom((1 - eta[-2]) * ch[j], x1 - le[j] - ch[j], ndn)
        X[:, j] = np.concatenate([g, le[j] + ch[j] * eta[1:-1], h])
    ile, ite = nup, nup + nc
    # half thickness on the fin (zero ahead of it and beyond the tip), blunt trailing edges continue aft
    half = np.zeros((ni + 1, nj + 1))
    prof = np.interp(eta, [0, max(f.a1, 1e-9), max(1 - f.a2, f.a1 + 1e-9), 1 + 1e-9], [0, 1, 1, f.te / f.t if f.t > 0 else 0]) if f.t > 0 else 0 * eta
    for j in range(njf + 1):
        tj = 0.5 * f.t * (ch[j] / f.cr if f.toc else 1.0)
        half[ile:ite + 1, j] = tj * prof
        half[ite:, j] = tj * prof[-1]
    rr = r[None, :]
    asym = np.arcsin(np.clip(half / rr, 0, 0.9))
    if not lift:
        phi1 = np.pi / f.N
        planes = nk + 1
        # first spacing about one radial cell, uniform growth
        P = np.zeros((ni + 1, nj + 1, planes))
        base = _geom(min(h0, phi1 / nk), phi1, nk) / phi1
        for k in range(planes): P[..., k] = asym + (phi1 - asym) * base[k]
    else:
        kh = nk // 2; planes = nk + 2
        P = np.zeros((ni + 1, nj + 1, planes)); q = np.pi / 2
        base = _geom(min(h0, q / kh), q, kh) / q
        for k in range(kh + 1):
            P[..., kh + 1 + k] = asym + (q - asym) * base[k]
            P[..., kh - k] = -(asym + (q - asym) * base[k])
    Xn = np.zeros(P.shape + (3,))
    Xn[..., 0] = X[..., None]; Xn[..., 1] = rr[..., None] * np.cos(P); Xn[..., 2] = rr[..., None] * np.sin(P)
    solid = np.zeros((ni, nj), np.int32); solid[ile:ite, :njf] = 1
    return Xn, solid, (ile, ite, njf)


def _quad(a, b, c, d): return 0.5 * np.cross(c - a, d - b)


def metrics(Xn, lift):
    nk = Xn.shape[2] - (2 if lift else 1); kh = nk // 2
    lo = np.arange(nk); hi = lo + 1
    if lift: lo = np.where(lo >= kh, lo + 1, lo); hi = lo + 1
    a = Xn[:, :, lo]; b = Xn[:, :, hi]
    Si = _quad(a[:, :-1], a[:, 1:], b[:, 1:], b[:, :-1])          # +x
    Sj = _quad(a[:-1], b[:-1], b[1:], a[1:])                       # +r
    Sk = _quad(Xn[:-1, :-1], Xn[1:, :-1], Xn[1:, 1:], Xn[:-1, 1:])  # +phi, all planes
    c = lambda q0, q1, q2, q3: 0.25 * (q0 + q1 + q2 + q3)
    ci = c(a[:, :-1], a[:, 1:], b[:, 1:], b[:, :-1]); cj = c(a[:-1], b[:-1], b[1:], a[1:])
    ck = c(Xn[:-1, :-1], Xn[1:, :-1], Xn[1:, 1:], Xn[:-1, 1:])
    V = ((ci[1:] * Si[1:]).sum(-1) - (ci[:-1] * Si[:-1]).sum(-1) + (cj[:, 1:] * Sj[:, 1:]).sum(-1) - (cj[:, :-1] * Sj[:, :-1]).sum(-1)
         + (ck[:, :, hi] * Sk[:, :, hi]).sum(-1) - (ck[:, :, lo] * Sk[:, :, lo]).sum(-1)) / 3
    if V.min() <= 0: raise ValueError(f"negative volume {V.min()} of {V.mean()}")
    return Si, Sj, Sk, V


@wp.func
def prim(q: vec5) -> vec5:
    u = q[1] / q[0]; v = q[2] / q[0]; w = q[3] / q[0]
    return vec5(q[0], u, v, w, 0.4 * (q[4] - 0.5 * q[0] * (u * u + v * v + w * w)))


@wp.func
def flux(L: vec5, R: vec5, S: wp.vec3) -> vec5:
    A = wp.length(S); n = S / wp.max(A, 1.0e-20)
    vl = wp.vec3(L[1], L[2], L[3]); vr = wp.vec3(R[1], R[2], R[3])
    ul = wp.dot(vl, n); ur = wp.dot(vr, n)
    cb = 0.5 * (wp.sqrt(1.4 * L[4] / L[0]) + wp.sqrt(1.4 * R[4] / R[0]))
    ml = ul / cb; mr = ur / cb
    kl = 0.5 * wp.dot(vl, vl); kr = 0.5 * wp.dot(vr, vr)
    mh = wp.min(1.0, wp.sqrt(kl + kr) / cb)
    chi = (1.0 - mh) * (1.0 - mh)
    g = -wp.max(wp.min(ml, 0.0), -1.0) * wp.min(wp.max(mr, 0.0), 1.0)
    vb = (L[0] * wp.abs(ul) + R[0] * wp.abs(ur)) / (L[0] + R[0])
    al = (1.0 - g) * vb + g * wp.abs(ul); ar = (1.0 - g) * vb + g * wp.abs(ur)
    md = 0.5 * (L[0] * (ul + al) + R[0] * (ur - ar) - chi / cb * (R[4] - L[4]))
    fl = 0.5 * (1.0 + wp.sign(ml)); fr = 0.5 * (1.0 - wp.sign(mr))
    if wp.abs(ml) < 1.0: fl = 0.25 * (ml + 1.0) * (ml + 1.0) * (2.0 - ml)
    if wp.abs(mr) < 1.0: fr = 0.25 * (mr - 1.0) * (mr - 1.0) * (2.0 + mr)
    p = 0.5 * (L[4] + R[4]) + 0.5 * (fl - fr) * (L[4] - R[4]) + mh * cb * (fl + fr - 1.0) * 0.5 * (L[0] + R[0]) * cb
    a = 0.5 * (md + wp.abs(md)); b = 0.5 * (md - wp.abs(md))
    return vec5(a + b, a * L[1] + b * R[1] + p * n[0], a * L[2] + b * R[2] + p * n[1], a * L[3] + b * R[3] + p * n[2],
                a * (3.5 * L[4] / L[0] + kl) + b * (3.5 * R[4] / R[0] + kr)) * A


@wp.func
def mirror(q: vec5, S: wp.vec3) -> vec5:
    n = wp.normalize(S); v = wp.vec3(q[1], q[2], q[3]); v = v - 2.0 * wp.dot(v, n) * n
    return vec5(q[0], v[0], v[1], v[2], q[4])


@wp.func
def wallp(p0: float, p1: float) -> float:
    return p0 + 0.5 * wp.clamp(p0 - p1, -0.3 * p0, 0.3 * p0)


@wp.func
def two(a: vec5, c: vec5, d: vec5, e: vec5, S: wp.vec3, o2: float) -> vec5:
    return flux(recon(a, c, d, o2), recon(c, d, e, -o2), S)


@wp.struct
class Dat:
    Si: wp.array(dtype=wp.vec3, ndim=4)
    Sj: wp.array(dtype=wp.vec3, ndim=4)
    Sk: wp.array(dtype=wp.vec3, ndim=4)
    V: wp.array(dtype=float, ndim=4)
    solid: wp.array(dtype=int, ndim=3)
    Fi: wp.array(dtype=vec5, ndim=4)      # inflow state (b, j, k, 0)
    ni: int
    nj: int
    nk: int
    kh: int                               # 0 = no slit


@wp.func
def at(Q: wp.array(dtype=vec5, ndim=4), g: Dat, b: int, i: int, j: int, k: int) -> vec5:
    if i < 0 or j >= g.nj:
        return g.Fi[b, wp.min(j, g.nj - 1), k, 0]
    return prim(Q[b, wp.min(i, g.ni - 1), j, k])


@wp.func
def fi(Q: wp.array(dtype=vec5, ndim=4), g: Dat, b: int, i: int, j: int, k: int, o2: float) -> vec5:
    e = at(Q, g, b, i, j, k); d2 = at(Q, g, b, i + 1, j, k)
    if i == g.ni and e[1] < wp.sqrt(1.4 * e[4] / e[0]):      # subsonic outflow holds the static pressure
        e[4] = 1.0 / 1.4; d2[4] = 1.0 / 1.4
    return two(at(Q, g, b, i - 2, j, k), at(Q, g, b, i - 1, j, k), e, d2, g.Si[b, i, j, k], o2)


@wp.func
def fj(Q: wp.array(dtype=vec5, ndim=4), g: Dat, b: int, i: int, j: int, k: int, o2: float) -> vec5:
    S = g.Sj[b, i, j, k]
    if j == 0:
        p = wallp(prim(Q[b, i, 0, k])[4], prim(Q[b, i, 1, k])[4])
        return vec5(0.0, p * S[0], p * S[1], p * S[2], 0.0)
    if j == 1:
        a = mirror(at(Q, g, b, i, 0, k), g.Sj[b, i, 0, k])
    else:
        a = at(Q, g, b, i, j - 2, k)
    return two(a, at(Q, g, b, i, j - 1, k), at(Q, g, b, i, j, k), at(Q, g, b, i, j + 1, k), S, o2)


@wp.func
def fk(Q: wp.array(dtype=vec5, ndim=4), g: Dat, b: int, i: int, j: int, k: int, up: int, o2: float) -> vec5:
    """k-face k of the cell above it (up = 1) or below it (up = 0)."""
    pl = k
    if g.kh > 0 and (k > g.kh or (k == g.kh and up == 1)):
        pl = k + 1
    S = g.Sk[b, i, j, pl]
    wall = k == 0 or k == g.nk or (g.kh > 0 and k == g.kh and g.solid[b, i, j] == 1)
    if wall:
        p = 0.0
        if up == 1:
            p = wallp(prim(Q[b, i, j, k])[4], prim(Q[b, i, j, k + 1])[4])
        else:
            p = wallp(prim(Q[b, i, j, k - 1])[4], prim(Q[b, i, j, k - 2])[4])
        return vec5(0.0, p * S[0], p * S[1], p * S[2], 0.0)
    c = at(Q, g, b, i, j, k - 1); d = at(Q, g, b, i, j, k)
    a = c; e = d
    slit = g.kh > 0 and g.solid[b, i, j] == 1
    if k - 2 >= 0 and not (slit and k - 1 == g.kh):
        a = at(Q, g, b, i, j, k - 2)
    else:
        q = k - 1
        if g.kh > 0 and q >= g.kh: q = q + 1
        a = mirror(c, g.Sk[b, i, j, q])
    if k + 1 < g.nk and not (slit and k + 1 == g.kh):
        e = at(Q, g, b, i, j, k + 1)
    else:
        q = k + 1
        if g.kh > 0 and q > g.kh: q = q + 1
        e = mirror(d, g.Sk[b, i, j, q])
    return two(a, c, d, e, S, o2)


@wp.kernel
def stage(Q: wp.array(dtype=vec5, ndim=4), Q0: wp.array(dtype=vec5, ndim=4), out: wp.array(dtype=vec5, ndim=4),
          g: Dat, alpha: float, cfl: float, o2: float):
    b, i, j, k = wp.tid()
    res = fi(Q, g, b, i + 1, j, k, o2) - fi(Q, g, b, i, j, k, o2) + fj(Q, g, b, i, j + 1, k, o2) - fj(Q, g, b, i, j, k, o2)
    res = res + fk(Q, g, b, i, j, k + 1, 0, o2) - fk(Q, g, b, i, j, k, 1, o2)
    q = prim(Q[b, i, j, k]); v = wp.vec3(q[1], q[2], q[3]); c = wp.sqrt(1.4 * q[4] / q[0])
    pl = k
    if g.kh > 0 and k >= g.kh: pl = k + 1
    a1 = 0.5 * (g.Si[b, i, j, k] + g.Si[b, i + 1, j, k]); a2 = 0.5 * (g.Sj[b, i, j, k] + g.Sj[b, i, j + 1, k])
    a3 = 0.5 * (g.Sk[b, i, j, pl] + g.Sk[b, i, j, pl + 1])
    lam = wp.abs(wp.dot(v, a1)) + wp.abs(wp.dot(v, a2)) + wp.abs(wp.dot(v, a3)) + c * (wp.length(a1) + wp.length(a2) + wp.length(a3))
    dt = alpha * cfl / lam
    o = Q0[b, i, j, k] - res * dt
    if not (o[0] > 1.0e-3 and prim(o)[4] > 1.0e-3):
        o = Q0[b, i, j, k] - res * (0.1 * dt)
        if not (o[0] > 1.0e-3 and prim(o)[4] > 1.0e-3): o = Q0[b, i, j, k]
    out[b, i, j, k] = o


@wp.kernel
def init(Q: wp.array(dtype=vec5, ndim=4), g: Dat):
    b, i, j, k = wp.tid()
    q = g.Fi[b, j, k, 0]
    Q[b, i, j, k] = vec5(q[0], q[0] * q[1], q[0] * q[2], q[0] * q[3], q[4] / 0.4 + 0.5 * q[0] * (q[1] * q[1] + q[2] * q[2] + q[3] * q[3]))


@wp.kernel
def walls(Q: wp.array(dtype=vec5, ndim=4), g: Dat, pf: wp.array(dtype=float, ndim=4), pb: wp.array(dtype=float, ndim=3)):
    b, i, j, k = wp.tid()
    if k == 0:
        pf[b, i, j, 0] = wallp(prim(Q[b, i, j, g.kh])[4], prim(Q[b, i, j, g.kh + 1])[4])
        if g.kh > 0: pf[b, i, j, 1] = wallp(prim(Q[b, i, j, g.kh - 1])[4], prim(Q[b, i, j, g.kh - 2])[4])
    if j == 0: pb[b, i, k] = wallp(prim(Q[b, i, 0, k])[4], prim(Q[b, i, 1, k])[4])


def solve(fins, machs, alpha=0.0, ni=128, nj=52, nk=24, iters=4000, cfl=1.1, tol=1e-4, check=250, start=500, device=None):
    """alpha = 0: drag mode, returns cd per fin on its planform area (both faces).
    alpha > 0 (radians): lift mode, returns cn of one fin and of the body carry-over (half body) on the same area,
    and the chordwise centre of the fin normal force from the root leading edge."""
    lift = alpha > 0; B = len(fins); kh = nk // 2 if lift else 0
    N = [nodes(f, m, ni, nj, nk, lift) for f, m in zip(fins, machs)]
    M = [metrics(n[0], lift) for n in N]
    g = Dat(); w = lambda a, t: wp.array(np.stack(a).astype(np.float32), dtype=t, device=device)
    g.Si, g.Sj, g.Sk = (w([m[q] for m in M], wp.vec3) for q in range(3)); g.V = w([m[3] for m in M], float)
    g.solid = wp.array(np.stack([n[1] for n in N]), dtype=int, device=device)
    g.ni, g.nj, g.nk, g.kh = ni, nj, nk, kh
    F = np.zeros((B, nj, nk, 1, 5), np.float32)
    for b, (f, m) in enumerate(zip(fins, machs)):
        X = N[b][0]; lo = np.arange(nk); lo = np.where(lo >= kh, lo + 1, lo) if lift else lo
        yz = 0.25 * (X[0, :-1][:, lo] + X[0, 1:][:, lo] + X[0, :-1][:, lo + 1] + X[0, 1:][:, lo + 1])[..., 1:]
        r2 = (yz ** 2).sum(-1); y, z = yz[..., 0], yz[..., 1]; W = m * np.sin(alpha)
        # crossflow W along +z about a cylinder
        u = np.full_like(y, m * np.cos(alpha)); vy = -2 * W * f.R ** 2 * y * z / r2 ** 2; vz = W * (1 + f.R ** 2 * (y * y - z * z) / r2 ** 2)
        T = 1 + 0.2 * (m * m - u * u - vy * vy - vz * vz)
        F[b, :, :, 0] = np.stack([T ** 2.5, u, vy, vz, T ** 3.5 / 1.4], -1)
    g.Fi = wp.array(F, dtype=vec5, device=device)
    sh = (B, ni, nj, nk)
    Q = wp.zeros(sh, dtype=vec5, device=device); Q0 = wp.zeros_like(Q); T = wp.zeros_like(Q)
    pf = wp.zeros((B, ni, nj, 2), dtype=float, device=device); pb = wp.zeros((B, ni, nk), dtype=float, device=device)
    wp.launch(init, sh, [Q, g], device=device)
    last, it = None, 0
    while it < iters:
        for n in range(check):
            c = cfl * min(1.0, 0.25 + (it + n) / 300.0); o2 = min(1.0, max(0.0, (it + n - start) / 250.0))
            wp.copy(Q0, Q)
            for a in (0.1084, 0.2602, 0.5052, 1.0):
                wp.launch(stage, sh, [Q, Q0, T, g, a, c, o2], device=device); Q, T = T, Q
        it += check
        wp.launch(walls, sh, [Q, g, pf, pb], device=device)
        A, Bp = pf.numpy() - 1 / 1.4, pb.numpy() - 1 / 1.4
        val = np.zeros((B, 4))
        for b, (f, m) in enumerate(zip(fins, machs)):
            q = 0.5 * m * m * f.area; s = N[b][1][..., None]; Sk = M[b][2]
            if not lift:
                val[b, 0] = 2 * (A[b, ..., 0] * -Sk[:, :, 0, 0] * N[b][1]).sum() / q
            else:
                Fz = (-(A[b, ..., 0]) * Sk[:, :, kh + 1, 2] + A[b, ..., 1] * Sk[:, :, kh, 2]) * N[b][1]
                xc = 0.25 * (N[b][0][1:, 1:, kh, 0] + N[b][0][:-1, 1:, kh, 0] + N[b][0][1:, :-1, kh, 0] + N[b][0][:-1, :-1, kh, 0])
                Fb = -(Bp[b] - Bp[b][:1]) * M[b][1][:, 0, :, 2]
                val[b, 0] = Fz.sum() / q; val[b, 1] = -Fb.sum() / q * -1; val[b, 2] = (Fz * xc).sum() / Fz.sum()
                val[b, 3] = 2 * 0
        if last is not None and it > start + 2 * check:
            drift = np.abs(val[:, :2] - last[:, :2]).max(1) / np.maximum(np.abs(val[:, 0]), 1e-6)
            if drift.max() < tol * 10: break
        last = val.copy()
    return val, drift, it
