package info.openrocket.core.aerodynamics.barrowman;

/**
 * Linearised supersonic lift of a thin flat trapezoidal wing by the Mach-box method, the source
 * of the {@link SupersonicFinLift} table and the reference it is tested against.
 * <p>
 * Method: Pines, Dugundji &amp; Neuringer, "Aerodynamic flutter derivatives for a flexible wing
 * with supersonic and subsonic edges", J. Aeronaut. Sci. 22 (1955) 693-700, steady case;
 * Zartarian &amp; Hsu, "Theoretical studies on the prediction of unsteady supersonic airloads
 * on elastic wings", WADC TR 56-97 (1955). The upper-surface potential of the lifting flat plate
 * in linearised supersonic flow is the source integral
 * <pre>
 *   phi(x, Y) = -(1 / (pi beta)) Integral w(xi, eta) d xi d eta / sqrt((x - xi)^2 - (Y - eta)^2)
 * </pre>
 * over the forecone of (x, Y), in the stretched span coordinate Y = beta y (Ames Research Staff,
 * NACA Report 1135; Evvard, NACA Report 951). The plane z = 0 is divided into square boxes of
 * side h in (x, Y), whose sides are therefore along the Mach lines' projection at 45 deg. On the
 * wing w = -V alpha; on the "diaphragm" (off the wing, ahead of a subsonic edge or outboard of a
 * tip) the pressure jump vanishes and so does phi; in the wake the pressure jump vanishes and phi
 * is constant downstream. The boxes are solved row by row downstream, each condition fixing the
 * unknown upwash of a diaphragm or wake box from the influence of the boxes ahead of it. The lift
 * is rho V times the span integral of the circulation 2 phi at the trailing edge, where phi is
 * extrapolated from the last two wing boxes of each column to the exact trailing edge.
 * <p>
 * The result has an error proportional to h, so two box sizes h and h/2 are combined by
 * Richardson extrapolation, at three base sizes of which the median is kept. A swept-back
 * trailing edge is solved in reversed flow (the reversibility theorem). With a trailing edge swept
 * back far inside the Mach cone the solution does not converge (SupersonicFinLift.MAX_A_TAN_TE). Checked against exact linear theory in the test: the rectangular wing
 * (Bonney), the delta wing with subsonic and supersonic leading edges (Puckett &amp; Stewart),
 * slender-wing theory as beta A goes to 0 (R. T. Jones, NACA Report 835), and the DATCOM
 * 4.1.3.2 design-chart readings of its sample problems.
 */
final class MachBoxWingLift {

	private MachBoxWingLift() {
	}

	/**
	 * beta C_N,alpha / 4 of the two-panel trapezoidal wing, the ratio of its lift-curve slope to the
	 * two-dimensional Ackeret value 4 / beta, by Richardson extrapolation of two Mach-box solutions.
	 *
	 * @param betaA     beta times the aspect ratio of the two panels joined at the root
	 * @param aTanLE    aspect ratio times the tangent of the leading-edge sweep (>= 0)
	 * @param taper     tip chord over root chord, 0..1
	 * @param rows      target number of box rows of the finer solution
	 * @param minSpan   least span boxes per panel of the finer solution
	 * @param maxSpan   most span boxes per panel of the finer solution
	 * @return beta CNa / 4
	 */
	static double betaCNaOver4(double betaA, double aTanLE, double taper, int rows, int minSpan, int maxSpan) {
		// Root chord 1; beta = 1 after the stretching, so the aspect ratio is beta A.
		double semiSpan = betaA * (1 + taper) / 4;
		double tipLE = aTanLE * (1 + taper) / 4;
		// A swept-back trailing edge is solved in reversed flow, where it becomes a swept-forward
		// leading edge: by the reversibility theorem the lift-curve slope is the same (Brown, NACA
		// TN 1944; Harmon, NACA Report 925; the route DATCOM 4.1.3.2 takes for swept-forward
		// edges), and the box staircase along a swept-back subsonic trailing edge converges
		// slowly where the same edge as a leading edge does not.
		if (tipLE + taper > 1.0) {
			tipLE = 1.0 - tipLE - taper;
		}
		double xMax = Math.max(1.0, tipLE + taper) - Math.min(0.0, tipLE);
		double rowsPerSpanBox = xMax / semiSpan;
		int base = (int) Math.round(Math.max(minSpan, Math.min(maxSpan, rows / rowsPerSpanBox)));
		// Richardson extrapolation of (n, 2n) pairs at three base sizes; the median rejects the
		// aliasing of an edge staircase with one particular grid.
		double[] r = new double[3];
		for (int k = 0; k < 3; k++) {
			int fine = (int) Math.round(base * (1 + 0.25 * k));
			fine = Math.max(4, fine - fine % 2);
			double a = solve(semiSpan, tipLE, taper, fine / 2);
			double b = solve(semiSpan, tipLE, taper, fine);
			r[k] = 2 * b - a;
		}
		java.util.Arrays.sort(r);
		return r[1];
	}

	/** Mach-box beta CNa / 4 with n boxes across the semispan. */
	static double solve(double semiSpan, double tipLE, double taper, int n) {
		return solve(semiSpan, tipLE, taper, n, 0.0);
	}

	/**
	 * Mach-box beta CNa / 4 with n boxes across the semispan and the planform moved downstream by
	 * offset box lengths relative to the grid.
	 */
	static double solve(double semiSpan, double tipLE, double taper, int n, double offset) {
		double h = semiSpan / n;
		// A forward-swept leading edge (tipLE < 0, as in reversed flow) shifts the origin to the tip.
		double shift = Math.max(0.0, -tipLE) + offset * h;
		double rootLE = shift;
		tipLE += shift;
		double rootTE = 1.0 + shift;
		double tipTE = tipLE + taper;
		double xMax = Math.max(rootTE, tipTE);
		int rows = (int) Math.ceil(xMax / h) + 1;
		int side = n + rows + 2;
		int cols = 2 * side;
		double[][] c = coefficients(rows);

		double[] yc = new double[cols];
		boolean[] onSpan = new boolean[cols];
		double[] xle = new double[cols];
		double[] xte = new double[cols];
		for (int j = 0; j < cols; j++) {
			yc[j] = Math.abs((j - side + 0.5) * h);
			onSpan[j] = yc[j] < semiSpan;
			double f = Math.min(yc[j] / semiSpan, 1.0);
			xle[j] = rootLE + f * (tipLE - rootLE);
			xte[j] = rootTE + f * (tipTE - rootTE);
		}

		double[][] w = new double[rows][cols];
		double[][] phi = new double[rows][cols];
		double[] acc = new double[cols];
		double c00 = c[0][0];
		int[] lastWing = new int[cols];
		java.util.Arrays.fill(lastWing, -1);
		for (int i = 0; i < rows; i++) {
			double x = (i + 0.5) * h;
			java.util.Arrays.fill(acc, 0);
			for (int k = 1; k <= i; k++) {
				double[] wr = w[i - k];
				double[] ck = c[k];
				for (int j = 0; j < cols; j++) {
					int lo = Math.max(0, j - k - 1);
					int hi = Math.min(cols - 1, j + k + 1);
					double s = 0;
					for (int jj = lo; jj <= hi; jj++) {
						double wv = wr[jj];
						if (wv != 0) {
							s += wv * ck[Math.abs(j - jj)];
						}
					}
					acc[j] += s;
				}
			}
			for (int j = 0; j < cols; j++) {
				boolean wing = onSpan[j] && x >= xle[j] && x <= xte[j];
				boolean wake = onSpan[j] && x > xte[j];
				double wv;
				if (wing) {
					wv = -1.0;
					lastWing[j] = i;
				} else if (wake) {
					double prev = i > 0 ? phi[i - 1][j] : 0;
					wv = (-Math.PI * prev - acc[j]) / c00;
				} else {
					wv = -acc[j] / c00;
				}
				w[i][j] = wv;
				phi[i][j] = -(acc[j] + wv * c00) / Math.PI;
			}
		}

		// Lift = sum over columns of circulation 2 phi(TE) times the column width h (beta = 1);
		// CNa = 2 L / S with S = 2 * semiSpan * (1 + taper) / 2 and phi per (V alpha h).
		double lift = 0;
		for (int j = 0; j < cols; j++) {
			int k = lastWing[j];
			if (!onSpan[j] || k < 0) {
				continue;
			}
			double slope = k >= 1 ? phi[k][j] - phi[k - 1][j] : phi[k][j] / 0.5;
			double xk = (k + 0.5) * h;
			double phiTE = phi[k][j] + slope * (xte[j] - xk) / h;
			lift += 2 * phiTE * h * h;
		}
		double area = semiSpan * (1 + taper);
		double cna = 2 * lift / area;
		return cna / 4;
	}

	/**
	 * Influence coefficients of a unit box: c[n][m] is the integral of
	 * 1 / sqrt(X^2 - Y^2) over the part of the box centred n rows ahead and m columns aside of
	 * the receiving point that lies in its forecone (Y inner integral in closed form, X by
	 * Gauss-Legendre quadrature between the points where the forecone cuts the box sides).
	 */
	static double[][] coefficients(int rows) {
		double[][] c = new double[rows + 1][];
		for (int n = 0; n <= rows; n++) {
			c[n] = new double[n + 2];
			for (int m = 0; m <= n + 1; m++) {
				c[n][m] = coefficient(n, m);
			}
		}
		return c;
	}

	private static final double[] GL_X;
	private static final double[] GL_W;

	static {
		// 16-point Gauss-Legendre nodes and weights on [-1, 1]
		int n = 16;
		GL_X = new double[n];
		GL_W = new double[n];
		for (int i = 0; i < n; i++) {
			double z = Math.cos(Math.PI * (i + 0.75) / (n + 0.5));
			for (int it = 0; it < 100; it++) {
				double p1 = 1, p2 = 0;
				for (int k = 1; k <= n; k++) {
					double p3 = p2;
					p2 = p1;
					p1 = ((2 * k - 1) * z * p2 - (k - 1) * p3) / k;
				}
				double pp = n * (z * p1 - p2) / (z * z - 1);
				double z1 = z;
				z = z1 - p1 / pp;
				if (Math.abs(z - z1) < 1e-15) {
					GL_X[i] = z;
					GL_W[i] = 2 / ((1 - z * z) * pp * pp);
					break;
				}
			}
		}
	}

	static double coefficient(int n, int m) {
		double x0 = Math.max(n - 0.5, 0.0);
		double x1 = n + 0.5;
		double y1 = m - 0.5;
		double y2 = m + 0.5;
		double[] bp = { x0, Math.abs(y1), Math.abs(y2), x1 };
		java.util.Arrays.sort(bp);
		double total = 0;
		for (int s = 0; s < 3; s++) {
			double a = Math.max(bp[s], x0);
			double b = Math.min(bp[s + 1], x1);
			if (b <= a) {
				continue;
			}
			for (int g = 0; g < GL_X.length; g++) {
				double x = 0.5 * (b - a) * GL_X[g] + 0.5 * (a + b);
				double lo = Math.max(y1, -x);
				double hi = Math.min(y2, x);
				if (hi > lo) {
					total += 0.5 * (b - a) * GL_W[g] * (Math.asin(hi / x) - Math.asin(lo / x));
				}
			}
		}
		return total;
	}
}
