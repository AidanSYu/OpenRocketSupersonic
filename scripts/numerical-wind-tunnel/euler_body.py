"""Batched finite-volume Euler solver for bodies of revolution, on the GPU (NVIDIA Warp).

One kernel call advances every cell of every case. nk = 1 is axisymmetric flow; nk > 1 resolves the
half-plane 0 <= phi <= pi of a body at incidence. Velocities are the cylindrical components (u, v, w).

Units: rho_inf = 1, a_inf = 1, p_inf = 1/gamma. Second-order MUSCL (van Albada), SLAU2 flux (no
carbuncle on blunt noses, low dissipation at low Mach), four-stage local-time-step Runge-Kutta.
The body is followed by a sting of its end radius, so no base flow is computed.
"""
import numpy as np
import warp as wp

wp.config.quiet = True
G = 1.4
vec5 = wp.types.vector(length=5, dtype=wp.float32)


# ---------------------------------------------------------------- geometry
def _radius(shape, x, p):
    """Unit nose profile r(x), 0 <= x <= 1, r(1) = 1. f is the fineness L/(2R)."""
    x = np.clip(x, 0.0, 1.0)
    if shape == "cone":
        return x
    if shape == "power":
        return x ** p[0]
    if shape == "haack":
        t = np.arccos(1 - 2 * x)
        return np.sqrt(np.maximum(t - np.sin(2 * t) / 2 + p[0] * np.sin(t) ** 3, 0) / np.pi)
    if shape == "ellipsoid":
        return np.sqrt(np.maximum(1 - (1 - x) ** 2, 0))
    if shape == "parabolic":
        return (2 * x - p[0] * x * x) / (2 - p[0])
    if shape == "ogive":                       # OpenRocket's secant ogive: p[0] = 1 tangent, 0 cone; p[1] = fineness
        k, L = p[0], 2 * p[1]
        if k < 1e-6: return x
        R = np.sqrt((L * L + 1) * (((2 - k) * L) ** 2 + k * k) / (4 * k * k)); xc = L / k
        return np.sqrt(np.maximum(R * R - (xc - L * x) ** 2, 0)) - np.sqrt(max(R * R - xc * xc, 0))
    raise ValueError(shape)


def body_profile(shape, fineness, param=None, cyl=4.0, tail=None, n=4001):
    """Dense (x, r) in base-radius units. tail = (length, end radius) adds a conical afterbody and
    a sting. cyl and lengths are in radii."""
    p = [param if param is not None else 1.0]
    if shape == "ogive":
        p = [1.0 if param is None else param, fineness]
    L = 2.0 * fineness
    t = (np.linspace(0, 1, n)) ** 3            # resolves blunt tips
    x = L * t
    r = _radius(shape, t, p)
    xs, rs, corners = [x], [r], [L]
    xe = L + cyl
    xs.append([xe]); rs.append([1.0])
    if tail is not None:
        corners += [xe, xe + tail[0]]
        xs.append([xe + tail[0]]); rs.append([tail[1]])
        xe = xe + tail[0]
        xs.append([xe + 3.0]); rs.append([tail[1]])
    return np.concatenate(xs), np.concatenate(rs), L, corners


def make_grid(prof, mach, ni, nj, d1=0.02, far=None):
    x, r, L, corners = prof
    s = np.concatenate([[0], np.cumsum(np.hypot(np.diff(x), np.diff(r)))])
    S = s[-1]
    sf = np.linspace(0, S, 8001)
    dens = np.full_like(sf, 1.0 / S)
    dens += 0.9 / (0.012 * L + sf) / np.log((0.012 * L + S) / (0.012 * L))
    for c in corners:
        sc = np.interp(c, x, s)
        w = 0.35
        dens += 0.18 * np.exp(-((sf - sc) / w) ** 2) / (w * 1.77)
    cum = np.concatenate([[0], np.cumsum(0.5 * (dens[1:] + dens[:-1]) * np.diff(sf))])
    si = np.interp(np.linspace(0, cum[-1], ni + 1), cum, sf)
    xb, rb = np.interp(si, s, x), np.interp(si, s, r)
    rb[0] = 0.0
    # ray angle: smoothed body normal, pi on the axis, never increasing
    xx, rr = np.interp(sf, s, x), np.interp(sf, s, r)
    th = np.arctan2(np.gradient(rr), np.gradient(xx))
    w = max(3, int(0.03 * L / S * 8001)) | 1
    ker = np.hanning(w + 2)[1:-1]; ker /= ker.sum()
    thp = np.pad(th, (w // 2, w // 2), mode="edge")
    ths = np.convolve(thp, ker, mode="valid")
    ell = 0.12 * L
    psi = np.pi / 2 + np.maximum(np.maximum(ths, 0), np.pi / 2 * np.exp(-sf / ell))
    psi = np.minimum.accumulate(psi)
    psi_i = np.interp(si, sf, psi)
    psi_i[0] = np.pi
    # outer boundary r_o(x) = c sqrt((x+a)^2 + 2 k (x+a))
    xe = x[-1]
    if far is None:
        if mach >= 1.25:
            mu = np.arcsin(1 / mach)
            slope = max(np.tan(min(mu + 0.12 + 0.16 / mach, 1.2)), np.tan(np.arctan(1 / (2 * L / 2)) * 1.25 + 0.05))
            Rf = 1.6 + slope * (xe + 1.0)
            a = 1.2 + 2.0 / (mach - 1.0) ** 1.0
        else:
            Rf, a = 40.0, 40.0
    else:
        Rf = a = far
    k = 0.5 * (xe + a) * (0.35 if mach >= 1.25 else 1.0) + 0.5
    c = Rf / np.sqrt((xe + a) ** 2 + 2 * k * (xe + a))
    lo, hi = np.zeros(ni + 1), np.full(ni + 1, 4 * (Rf + a))
    cp, sp = np.cos(psi_i), np.sin(psi_i)
    for _ in range(60):
        m = 0.5 * (lo + hi)
        xm, rm = xb + m * cp, rb + m * sp
        q = np.maximum(xm + a, 0)
        out = (rm >= c * np.sqrt(q * q + 2 * k * q)) | (xm <= -a)
        hi = np.where(out, m, hi); lo = np.where(out, lo, m)
    D = 0.5 * (lo + hi); D[0] = a
    e = np.arange(nj + 1) / nj
    X = np.zeros((ni + 1, nj + 1)); R = np.zeros_like(X)
    for i in range(ni + 1):
        dd = d1 / D[i]
        if dd * nj >= 1:
            t = e
        else:
            b0, b1 = 1e-6, 30.0
            for _ in range(50):
                b = 0.5 * (b0 + b1)
                if np.expm1(b / nj) / np.expm1(b) > dd: b0 = b
                else: b1 = b
            t = np.expm1(b * e) / np.expm1(b)
        X[i] = xb[i] + D[i] * t * cp[i]; R[i] = rb[i] + D[i] * t * sp[i]
    R[0] = 0.0
    return X, R


def metrics(X, R):
    """i-faces (ni+1, nj): normal toward +i; j-faces (ni, nj+1): normal toward +j; lengths included."""
    dx, dr = X[:, 1:] - X[:, :-1], R[:, 1:] - R[:, :-1]
    si = np.stack([dr, -dx, 0.5 * (R[:, 1:] + R[:, :-1])], -1)
    dx, dr = X[1:] - X[:-1], R[1:] - R[:-1]
    sj = np.stack([-dr, dx, 0.5 * (R[1:] + R[:-1])], -1)
    A = 0.5 * ((X[1:, 1:] - X[:-1, :-1]) * (R[:-1, 1:] - R[1:, :-1]) - (X[:-1, 1:] - X[1:, :-1]) * (R[1:, 1:] - R[:-1, :-1]))
    rc = 0.25 * (R[1:, 1:] + R[:-1, 1:] + R[1:, :-1] + R[:-1, :-1])
    if A.min() <= 0:
        raise ValueError(f"folded grid {A.min()}")
    return si.astype(np.float32), sj.astype(np.float32), np.stack([A, rc], -1).astype(np.float32)


# ---------------------------------------------------------------- kernels
@wp.func
def prim(q: vec5) -> vec5:
    u = q[1] / q[0]; v = q[2] / q[0]; w = q[3] / q[0]
    p = 0.4 * (q[4] - 0.5 * q[0] * (u * u + v * v + w * w))
    return vec5(q[0], u, v, w, p)


@wp.func
def alb(a: float, b: float) -> float:
    if a * b <= 0.0:
        return 0.0
    return a * b * (a + b) / (a * a + b * b + 1.0e-12)


@wp.func
def recon(m: vec5, c: vec5, p: vec5, s: float) -> vec5:
    o = vec5()
    for n in range(5):
        o[n] = c[n] + 0.5 * s * alb(c[n] - m[n], p[n] - c[n])
    if o[0] < 0.02 * c[0] or o[4] < 0.02 * c[4]:
        return c
    return o


@wp.func
def slau2(L: vec5, R: vec5, nx: float, nr: float, nf: float) -> vec5:
    unl = L[1] * nx + L[2] * nr + L[3] * nf
    unr = R[1] * nx + R[2] * nr + R[3] * nf
    cl = wp.sqrt(1.4 * L[4] / L[0]); cr = wp.sqrt(1.4 * R[4] / R[0])
    cb = 0.5 * (cl + cr)
    ml = unl / cb; mr = unr / cb
    q2 = 0.5 * (L[1] * L[1] + L[2] * L[2] + L[3] * L[3] + R[1] * R[1] + R[2] * R[2] + R[3] * R[3])
    mh = wp.min(1.0, wp.sqrt(q2) / cb)
    chi = (1.0 - mh) * (1.0 - mh)
    g = -wp.max(wp.min(ml, 0.0), -1.0) * wp.min(wp.max(mr, 0.0), 1.0)
    vb = (L[0] * wp.abs(unl) + R[0] * wp.abs(unr)) / (L[0] + R[0])
    vl = (1.0 - g) * vb + g * wp.abs(unl); vr = (1.0 - g) * vb + g * wp.abs(unr)
    md = 0.5 * (L[0] * (unl + vl) + R[0] * (unr - vr) - chi / cb * (R[4] - L[4]))
    if wp.abs(ml) < 1.0:
        fl = 0.25 * (ml + 1.0) * (ml + 1.0) * (2.0 - ml)
    else:
        fl = 0.5 * (1.0 + wp.sign(ml))
    if wp.abs(mr) < 1.0:
        fr = 0.25 * (mr - 1.0) * (mr - 1.0) * (2.0 + mr)
    else:
        fr = 0.5 * (1.0 - wp.sign(mr))
    # speed scale capped at the sound speed: uncapped, its wave speed breaks the time step above M 3
    pt = 0.5 * (L[4] + R[4]) + 0.5 * (fl - fr) * (L[4] - R[4]) + mh * cb * (fl + fr - 1.0) * 0.5 * (L[0] + R[0]) * cb
    hl = 3.5 * L[4] / L[0] + 0.5 * (L[1] * L[1] + L[2] * L[2] + L[3] * L[3])
    hr = 3.5 * R[4] / R[0] + 0.5 * (R[1] * R[1] + R[2] * R[2] + R[3] * R[3])
    a = 0.5 * (md + wp.abs(md)); b = 0.5 * (md - wp.abs(md))
    return vec5(a + b, a * L[1] + b * R[1] + pt * nx, a * L[2] + b * R[2] + pt * nr,
                a * L[3] + b * R[3] + pt * nf, a * hl + b * hr)


@wp.func
def get(Q: wp.array(dtype=vec5, ndim=4), inf: wp.array(dtype=wp.vec2), sj: wp.array(dtype=wp.vec3, ndim=3),
        b: int, i: int, j: int, k: int, ni: int, nj: int, nk: int) -> vec5:
    """Primitive state with ghost cells."""
    kk = k; sw = 1.0
    if k < 0:
        kk = -1 - k; sw = -1.0
    if k >= nk:
        kk = 2 * nk - 1 - k; sw = -1.0
    if j >= nj:
        M = inf[b][0]; al = inf[b][1]
        ph = (float(kk) + 0.5) * 3.14159265 / float(nk)
        va = 0.0; wa = 0.0
        if nk > 1:
            va = M * wp.sin(al) * wp.cos(ph); wa = -M * wp.sin(al) * wp.sin(ph)
        return vec5(1.0, M * wp.cos(al), va, wa * sw, 1.0 / 1.4)
    if i < 0:                                    # across the axis: phi -> pi - phi
        q = prim(Q[b, -1 - i, j, nk - 1 - kk])
        return vec5(q[0], q[1], -q[2], -q[3] * sw * wp.where(nk > 1, -1.0, 1.0) * -1.0, q[4])
    ii = wp.min(i, ni - 1)
    if j < 0:                                    # solid wall: mirror state
        q = prim(Q[b, ii, -1 - j, kk])
        n = sj[b, ii, 0]
        l = wp.sqrt(n[0] * n[0] + n[1] * n[1])
        un = (q[1] * n[0] + q[2] * n[1]) / l
        return vec5(q[0], q[1] - 2.0 * un * n[0] / l, q[2] - 2.0 * un * n[1] / l, q[3] * sw, q[4])
    q = prim(Q[b, ii, j, kk])
    if i >= ni and q[1] * q[1] < 1.4 * q[4] / q[0]:
        q[4] = 1.0 / 1.4
    q[3] = q[3] * sw
    return q


@wp.func
def flux_i(Q: wp.array(dtype=vec5, ndim=4), inf: wp.array(dtype=wp.vec2), si: wp.array(dtype=wp.vec3, ndim=3),
           sj: wp.array(dtype=wp.vec3, ndim=3), b: int, i: int, j: int, k: int, ni: int, nj: int, nk: int, o2: float) -> vec5:
    n = si[b, i, j]
    if n[2] <= 0.0 or i == 0:
        return vec5()
    l = wp.sqrt(n[0] * n[0] + n[1] * n[1])
    a = get(Q, inf, sj, b, i - 2, j, k, ni, nj, nk); c = get(Q, inf, sj, b, i - 1, j, k, ni, nj, nk)
    d = get(Q, inf, sj, b, i, j, k, ni, nj, nk); e = get(Q, inf, sj, b, i + 1, j, k, ni, nj, nk)
    return slau2(recon(a, c, d, o2), recon(c, d, e, -o2), n[0] / l, n[1] / l, 0.0) * (l * n[2])


@wp.func
def wall_p(Q: wp.array(dtype=vec5, ndim=4), b: int, i: int, k: int) -> float:
    p0 = prim(Q[b, i, 0, k])[4]; p1 = prim(Q[b, i, 1, k])[4]
    return wp.max(p0 + 0.5 * wp.min(wp.max(p0 - p1, -0.4 * p0), 0.4 * p0), 0.05 * p0)


@wp.func
def flux_j(Q: wp.array(dtype=vec5, ndim=4), inf: wp.array(dtype=wp.vec2), sj: wp.array(dtype=wp.vec3, ndim=3),
           b: int, i: int, j: int, k: int, ni: int, nj: int, nk: int, o2: float) -> vec5:
    n = sj[b, i, j]
    if j == 0:
        p = wall_p(Q, b, i, k)
        return vec5(0.0, p * n[0] * n[2], p * n[1] * n[2], 0.0, 0.0)
    l = wp.sqrt(n[0] * n[0] + n[1] * n[1])
    a = get(Q, inf, sj, b, i, j - 2, k, ni, nj, nk); c = get(Q, inf, sj, b, i, j - 1, k, ni, nj, nk)
    d = get(Q, inf, sj, b, i, j, k, ni, nj, nk); e = get(Q, inf, sj, b, i, j + 1, k, ni, nj, nk)
    return slau2(recon(a, c, d, o2), recon(c, d, e, -o2), n[0] / l, n[1] / l, 0.0) * (l * n[2])


@wp.func
def flux_k(Q: wp.array(dtype=vec5, ndim=4), inf: wp.array(dtype=wp.vec2), sj: wp.array(dtype=wp.vec3, ndim=3),
           b: int, i: int, j: int, k: int, ni: int, nj: int, nk: int, o2: float) -> vec5:
    a = get(Q, inf, sj, b, i, j, k - 2, ni, nj, nk); c = get(Q, inf, sj, b, i, j, k - 1, ni, nj, nk)
    d = get(Q, inf, sj, b, i, j, k, ni, nj, nk); e = get(Q, inf, sj, b, i, j, k + 1, ni, nj, nk)
    return slau2(recon(a, c, d, o2), recon(c, d, e, -o2), 0.0, 0.0, 1.0)


@wp.kernel
def stage(Q: wp.array(dtype=vec5, ndim=4), Q0: wp.array(dtype=vec5, ndim=4), out: wp.array(dtype=vec5, ndim=4),
          si: wp.array(dtype=wp.vec3, ndim=3), sj: wp.array(dtype=wp.vec3, ndim=3), vol: wp.array(dtype=wp.vec2, ndim=3),
          inf: wp.array(dtype=wp.vec2), ni: int, nj: int, nk: int, alpha: float, cfl: float, o2: float):
    b, i, j, k = wp.tid()
    A = vol[b, i, j][0]; rc = vol[b, i, j][1]
    res = flux_i(Q, inf, si, sj, b, i + 1, j, k, ni, nj, nk, o2) - flux_i(Q, inf, si, sj, b, i, j, k, ni, nj, nk, o2)
    res = res + flux_j(Q, inf, sj, b, i, j + 1, k, ni, nj, nk, o2) - flux_j(Q, inf, sj, b, i, j, k, ni, nj, nk, o2)
    q = prim(Q[b, i, j, k])
    n0 = si[b, i, j]; n1 = si[b, i + 1, j]; m0 = sj[b, i, j]; m1 = sj[b, i, j + 1]
    # discrete d(r n_r) keeps a uniform stream exactly uniform
    geo = n1[1] * n1[2] - n0[1] * n0[2] + m1[1] * m1[2] - m0[1] * m0[2]
    sr = q[4] * geo
    c = wp.sqrt(1.4 * q[4] / q[0])
    ax = 0.5 * (n0[0] + n1[0]); ar = 0.5 * (n0[1] + n1[1]); bx = 0.5 * (m0[0] + m1[0]); br = 0.5 * (m0[1] + m1[1])
    lam = wp.abs(q[1] * ax + q[2] * ar) + wp.abs(q[1] * bx + q[2] * br) + c * (wp.sqrt(ax * ax + ar * ar) + wp.sqrt(bx * bx + br * br))
    if nk > 1:
        dphi = 3.14159265 / float(nk)
        res = res + (flux_k(Q, inf, sj, b, i, j, k + 1, ni, nj, nk, o2) - flux_k(Q, inf, sj, b, i, j, k, ni, nj, nk, o2)) * (A / dphi)
        sr = sr + q[0] * q[3] * q[3] * A
        res[3] = res[3] + q[0] * q[2] * q[3] * A
        lam = lam + (wp.abs(q[3]) + c) * A / (rc * dphi)
    res[2] = res[2] - sr
    dt = cfl / lam                                # dt / A
    o = Q0[b, i, j, k] - res * (alpha * dt / rc)
    pr = prim(o)
    if not (o[0] > 1.0e-3 and pr[4] > 1.0e-3):
        o = Q0[b, i, j, k] - res * (0.1 * alpha * dt / rc)
        pr = prim(o)
        if not (o[0] > 1.0e-3 and pr[4] > 1.0e-3):
            o = Q0[b, i, j, k]
    out[b, i, j, k] = o


@wp.kernel
def init(Q: wp.array(dtype=vec5, ndim=4), inf: wp.array(dtype=wp.vec2), nk: int):
    b, i, j, k = wp.tid()
    M = inf[b][0]; al = inf[b][1]
    ph = (float(k) + 0.5) * 3.14159265 / float(nk)
    v = 0.0; w = 0.0
    if nk > 1:
        v = M * wp.sin(al) * wp.cos(ph); w = -M * wp.sin(al) * wp.sin(ph)
    u = M * wp.cos(al)
    Q[b, i, j, k] = vec5(1.0, u, v, w, 1.0 / 0.56 + 0.5 * (u * u + v * v + w * w))


@wp.kernel
def surf(Q: wp.array(dtype=vec5, ndim=4), P: wp.array(dtype=float, ndim=3)):
    b, i, k = wp.tid()
    P[b, i, k] = wall_p(Q, b, i, k)


def solve(profiles, machs, alphas=None, ni=192, nj=96, nk=1, iters=6000, cfl=1.1, tol=2e-5, d1=0.02, device=None, check=500, start=700):
    """Returns a list of dicts: x (face nodes), r, cp (ni, nk), and the convergence drift of CD."""
    B = len(profiles)
    alphas = np.zeros(B) if alphas is None else np.asarray(alphas, float)
    grids = [make_grid(p, m, ni, nj, d1) for p, m in zip(profiles, machs)]
    mets = [metrics(*g) for g in grids]
    si = wp.array(np.stack([m[0] for m in mets]), dtype=wp.vec3, device=device)
    sj = wp.array(np.stack([m[1] for m in mets]), dtype=wp.vec3, device=device)
    vol = wp.array(np.stack([m[2] for m in mets]), dtype=wp.vec2, device=device)
    inf = wp.array(np.stack([np.asarray(machs, float), alphas], 1).astype(np.float32), dtype=wp.vec2, device=device)
    sh = (B, ni, nj, nk)
    Q = wp.zeros(sh, dtype=vec5, device=device); Q0 = wp.zeros_like(Q); T = wp.zeros_like(Q)
    P = wp.zeros((B, ni, nk), dtype=float, device=device)
    wp.launch(init, sh, [Q, inf, nk], device=device)
    xs = np.stack([g[0][:, 0] for g in grids]); rs = np.stack([g[1][:, 0] for g in grids])
    q = 0.7 * np.asarray(machs, float) ** 2 / 1.4 * 1.0
    dA = np.diff(rs ** 2, axis=1)
    last = None; drift = np.full(B, np.inf); it = 0
    ring = []
    while it < iters:
        for n in range(check):
            c = cfl * min(1.0, 0.25 + (it + n) / 400.0)
            o2 = min(1.0, max(0.0, (it + n - start) / 300.0))
            wp.copy(Q0, Q)
            for a in (0.1084, 0.2602, 0.5052, 1.0):
                wp.launch(stage, sh, [Q, Q0, T, si, sj, vol, inf, ni, nj, nk, a, c, o2], device=device)
                Q, T = T, Q
        it += check
        wp.launch(surf, (B, ni, nk), [Q, P], device=device)
        cp = (P.numpy() - 1 / 1.4) / q[:, None, None]
        cd = (cp.mean(2) * dA).sum(1)
        ring = (ring + [cp])[-8:]
        if last is not None and it > start + 2 * check:
            drift = np.abs(cd - last)
            if drift.max() < tol: break
        last = cd
    mean = np.mean(ring, 0); spread = np.ptp([(c.mean(2) * dA).sum(1) for c in ring], 0)
    return [dict(x=xs[b], r=rs[b], cp=mean[b] if drift[b] > 1e-4 else cp[b], drift=float(drift[b]),
                 spread=float(spread[b]) if drift[b] > 1e-4 else 0.0, it=it) for b in range(B)]


def drag(res, x0=None, x1=None):
    """Pressure CD on the maximum frontal area (r = 1) between stations x0 and x1."""
    xm = 0.5 * (res["x"][1:] + res["x"][:-1])
    m = np.ones_like(xm, bool)
    if x0 is not None: m &= xm > x0
    if x1 is not None: m &= xm < x1
    return float((res["cp"].mean(1) * np.diff(res["r"] ** 2) * m).sum())


def normal_force(res, x1=None):
    """CN on pi r_max^2 and the x of its centre (radii from the nose), including the axial-pressure moment."""
    x, r, cp = res["x"], res["r"], res["cp"]
    nk = cp.shape[1]; ph = (np.arange(nk) + 0.5) * np.pi / nk
    # exact integral of cos over each cell for a piecewise-constant Cp
    w = np.sin((np.arange(nk) + 1) * np.pi / nk) - np.sin(np.arange(nk) * np.pi / nk)
    f = -(cp * w).sum(1) * 2 / np.pi              # per unit x, times r dx
    xm, rm = 0.5 * (x[1:] + x[:-1]), 0.5 * (r[1:] + r[:-1])
    m = np.ones_like(xm, bool) if x1 is None else xm < x1
    dn = f * rm * np.diff(x) * m
    dm = dn * xm + f * rm * np.diff(r) * rm * m
    return float(dn.sum()), float(dm.sum() / dn.sum())
