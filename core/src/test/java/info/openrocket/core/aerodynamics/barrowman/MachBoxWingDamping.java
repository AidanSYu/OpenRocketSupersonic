package info.openrocket.core.aerodynamics.barrowman;

import java.util.Arrays;

/**
 * Linearised supersonic pitch-damping derivatives of a thin flat trapezoidal wing by the Mach-box
 * method, the source of the {@link SupersonicFinDamping} table and the reference it is tested
 * against.
 * <p>
 * The steady solutions are those of {@link MachBoxWingLift} (Pines, Dugundji &amp; Neuringer,
 * J. Aeronaut. Sci. 22 (1955); Zartarian &amp; Hsu, WADC TR 56-97), solved in stretched
 * coordinates (beta = 1, root chord 1) for two downwash distributions on the wing: uniform
 * (incidence) and proportional to the distance x behind the root leading edge (pitch rate about
 * the root leading edge). The pitch-rate derivatives are steady results of the second. The
 * angle-of-attack-rate derivatives are the first-order term of the low-frequency expansion of the
 * linearised unsteady potential equation
 * <pre>
 *   beta^2 phi_xx - phi_yy - phi_zz + (2 M^2 / V) phi_xt + (M^2 / V^2) phi_tt = 0.
 * </pre>
 * For a downwash W(x, y) f(t) on the wing, with S[W] the steady solution for downwash W, the
 * potential to first order in frequency is
 * <pre>
 *   phi = S[W] f + (M^2 / (V beta^2)) (S[x W] - x S[W]) f'
 * </pre>
 * (the particular solution -(M^2 / (V beta^2)) x phi_0,t of the forced equation plus the steady
 * solution that restores the boundary condition, since L[x f] = x L[f] + 2 beta^2 f_x for the
 * steady operator L = beta^2 d_xx - d_yy - d_zz; checked against Harmon's closed forms for
 * rectangular wings, NACA Report 925, in MachBoxWingDampingTest), and the pressure jump
 * Delta Cp = (4 / V) (phi_x + phi_t / V)
 * gives, per unit alpha-dot c / V,
 * <pre>
 *   Delta Cp_1 = (4 / beta^3) [M^2 (S[x W]_x - x S[W]_x) - S[W]]    (stretched S, W = -1).
 * </pre>
 * In two-dimensional flow S[xW]_x = x S[W]_x and this is -4 x / beta^3, the classical result
 * (Garrick &amp; Rubinow, NACA Report 846: the lift lags the incidence, C_L,alpha-dot =
 * -2 / beta^3 per alpha-dot c / V). The finite span enters through S[x W]_x - x S[W]_x, which
 * vanishes outside the tip Mach cones.
 * <p>
 * Integrated over the wing, everything reduces to integrals of the two steady potentials over the
 * stretched planform (see {@link Integrals}), from which {@link #functions} forms the five
 * functions of beta A, A tan(Lambda_LE) and taper that {@link SupersonicFinDamping} tabulates
 * (lengths in root chords from the root leading edge). The trailing edge keeps the steady wake condition (phi constant downstream), exact for trailing
 * edges swept ahead of the Mach lines, an approximation for subsonic trailing edges.
 */
final class MachBoxWingDamping {

	private MachBoxWingDamping() {
	}

	/** Column integrals of one Mach-box solution. */
	static final class Integrals {
		/** Integral of phi(TE) dY, steady incidence (proportional to the lift). */
		double f0;
		/** Integral of (x_TE phi(TE) - int phi dx) dY (moment of the lift about the root LE). */
		double f1;
		/** Integral of (x_TE^2 phi(TE) - 2 int x phi dx) dY. */
		double f2;
		/** Integral of int phi dx dY. */
		double g0;
		/** Integral of int x phi dx dY. */
		double g1;
		/** f0 and f1 of the pitch-rate solution (downwash proportional to x). */
		double f0q;
		double f1q;
		/** Stretched planform area of the two panels. */
		double area;
	}

	/**
	 * Damping functions of the planform (see {@link SupersonicFinDamping}):
	 * { xcp, Tq0, PL, PM, GL, GM, beta CNa / 4 }.
	 */
	static double[] functions(Integrals s, double betaA) {
		double xcp = s.f1 / s.f0;
		double tq0 = xcp * xcp - s.f1q / s.f0;
		double qL = s.g0 / s.f0;
		double pL = (s.f0q - s.f1) / s.f0;
		double qM = s.g1 / s.f0;
		double pM = (s.f1q - s.f2) / s.f0;
		double b2 = betaA * betaA;
		return new double[] { xcp, tq0, pL, pM, (qL - pL) / b2, (qM - pM) / b2, s.f0 / s.area };
	}

	/**
	 * The damping functions by Richardson extrapolation of (n, 2n) Mach-box pairs at three base
	 * sizes, keeping the median of each function (as {@link MachBoxWingLift#betaCNaOver4}).
	 */
	static double[] derivatives(double betaA, double aTanLE, double taper, int rows, int minSpan, int maxSpan) {
		double semiSpan = betaA * (1 + taper) / 4;
		double tipLE = aTanLE * (1 + taper) / 4;
		double xMax = Math.max(1.0, tipLE + taper) - Math.min(0.0, tipLE);
		double rowsPerSpanBox = xMax / semiSpan;
		int base = (int) Math.round(Math.max(minSpan, Math.min(maxSpan, rows / rowsPerSpanBox)));
		double[][] r = new double[3][];
		for (int k = 0; k < 3; k++) {
			int fine = (int) Math.round(base * (1 + 0.25 * k));
			fine = Math.max(4, fine - fine % 2);
			double[] a = functions(solve(semiSpan, tipLE, taper, fine / 2), betaA);
			double[] b = functions(solve(semiSpan, tipLE, taper, fine), betaA);
			r[k] = new double[a.length];
			for (int i = 0; i < a.length; i++) {
				r[k][i] = 2 * b[i] - a[i];
			}
		}
		double[] out = new double[r[0].length];
		for (int i = 0; i < out.length; i++) {
			double[] v = { r[0][i], r[1][i], r[2][i] };
			Arrays.sort(v);
			out[i] = v[1];
		}
		return out;
	}

	/** Mach-box solution with n boxes across the semispan, forward flow. */
	static Integrals solve(double semiSpan, double tipLE, double taper, int n) {
		double h = semiSpan / n;
		double shift = Math.max(0.0, -tipLE);
		double rootLE = shift;
		double tLE = tipLE + shift;
		double rootTE = 1.0 + shift;
		double tipTE = tLE + taper;
		double xMax = Math.max(rootTE, tipTE);
		int rows = (int) Math.ceil(xMax / h) + 1;
		int side = n + rows + 2;
		int cols = 2 * side;
		double[][] c = MachBoxWingLift.coefficients(rows);

		double[] yc = new double[cols];
		boolean[] onSpan = new boolean[cols];
		double[] xle = new double[cols];
		double[] xte = new double[cols];
		for (int j = 0; j < cols; j++) {
			yc[j] = Math.abs((j - side + 0.5) * h);
			onSpan[j] = yc[j] < semiSpan;
			double f = Math.min(yc[j] / semiSpan, 1.0);
			xle[j] = rootLE + f * (tLE - rootLE);
			xte[j] = rootTE + f * (tipTE - rootTE);
		}

		// Two downwash cases solved together: s (w = -1) and q (w = -x, x from the root LE).
		double[][] ws = new double[rows][cols];
		double[][] wq = new double[rows][cols];
		double[][] ps = new double[rows][cols];
		double[][] pq = new double[rows][cols];
		boolean[][] wing = new boolean[rows][cols];
		double[] accS = new double[cols];
		double[] accQ = new double[cols];
		double c00 = c[0][0];
		for (int i = 0; i < rows; i++) {
			double x = (i + 0.5) * h;
			Arrays.fill(accS, 0);
			Arrays.fill(accQ, 0);
			for (int k = 1; k <= i; k++) {
				double[] rs = ws[i - k];
				double[] rq = wq[i - k];
				double[] ck = c[k];
				for (int j = 0; j < cols; j++) {
					int lo = Math.max(0, j - k - 1);
					int hi = Math.min(cols - 1, j + k + 1);
					double ss = 0;
					double sq = 0;
					for (int jj = lo; jj <= hi; jj++) {
						double cc = ck[Math.abs(j - jj)];
						ss += rs[jj] * cc;
						sq += rq[jj] * cc;
					}
					accS[j] += ss;
					accQ[j] += sq;
				}
			}
			for (int j = 0; j < cols; j++) {
				boolean onWing = onSpan[j] && x >= xle[j] && x <= xte[j];
				boolean wake = onSpan[j] && x > xte[j];
				double vs;
				double vq;
				if (onWing) {
					vs = -1.0;
					vq = -(x - rootLE);
					wing[i][j] = true;
				} else if (wake) {
					double prevS = i > 0 ? ps[i - 1][j] : 0;
					double prevQ = i > 0 ? pq[i - 1][j] : 0;
					vs = (-Math.PI * prevS - accS[j]) / c00;
					vq = (-Math.PI * prevQ - accQ[j]) / c00;
				} else {
					vs = -accS[j] / c00;
					vq = -accQ[j] / c00;
				}
				ws[i][j] = vs;
				wq[i][j] = vq;
				ps[i][j] = -(accS[j] + vs * c00) / Math.PI;
				pq[i][j] = -(accQ[j] + vq * c00) / Math.PI;
			}
		}

		Integrals out = new Integrals();
		out.area = semiSpan * (1 + taper);
		for (int j = 0; j < cols; j++) {
			if (!onSpan[j]) {
				continue;
			}
			int first = -1;
			int last = -1;
			for (int i = 0; i < rows; i++) {
				if (wing[i][j]) {
					if (first < 0) {
						first = i;
					}
					last = i;
				}
			}
			if (last < 0) {
				continue;
			}
			double xl = xle[j] - rootLE;
			double xt = xte[j] - rootLE;
			// phi (per unit box, times h for the potential) along the column, with phi = 0 at the
			// leading edge and phi extrapolated to the trailing edge, integrated by trapezoids
			double[] colS = column(ps, j, first, last, h, xle[j], xte[j]);
			double[] colQ = column(pq, j, first, last, h, xle[j], xte[j]);
			double phiTE = colS[0];
			double phiTEq = colQ[0];
			double iPhi = colS[1];
			double iXPhi = colS[2] - rootLE * colS[1];
			out.f0 += phiTE * h;
			out.f1 += (xt * phiTE - iPhi) * h;
			out.f2 += (xt * xt * phiTE - 2 * iXPhi) * h;
			out.g0 += iPhi * h;
			out.g1 += iXPhi * h;
			out.f0q += phiTEq * h;
			out.f1q += (xt * phiTEq - colQ[1]) * h;
		}
		return out;
	}

	/**
	 * Trailing-edge potential and the chordwise integrals of phi and x phi (x in grid
	 * coordinates) over one column, with the potential scaled by h (the box coefficients are
	 * per unit box).
	 */
	private static double[] column(double[][] phi, int j, int first, int last, double h, double xl, double xt) {
		double slope = last > first ? phi[last][j] - phi[last - 1][j] : phi[last][j] / 0.5;
		double xk = (last + 0.5) * h;
		double phiTE = (phi[last][j] + slope * (xt - xk) / h) * h;
		double prevX = xl;
		double prevP = 0;
		double i0 = 0;
		double i1 = 0;
		for (int i = first; i <= last; i++) {
			double x = (i + 0.5) * h;
			double p = phi[i][j] * h;
			double dx = x - prevX;
			i0 += 0.5 * (p + prevP) * dx;
			i1 += 0.5 * (p * x + prevP * prevX) * dx;
			prevX = x;
			prevP = p;
		}
		double dx = xt - prevX;
		i0 += 0.5 * (phiTE + prevP) * dx;
		i1 += 0.5 * (phiTE * xt + prevP * prevX) * dx;
		return new double[] { phiTE, i0, i1 };
	}
}
