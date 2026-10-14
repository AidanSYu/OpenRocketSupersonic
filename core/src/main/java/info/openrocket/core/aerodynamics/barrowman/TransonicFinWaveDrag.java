package info.openrocket.core.aerodynamics.barrowman;

/**
 * Transonic zero-lift thickness (wave) drag of a fin, from the transonic similarity rule.
 * <p>
 * The von Karman similarity rule, extended to wings of finite span by Spreiter, collapses the
 * zero-lift wave drag of a family of related sections onto one function,
 * <pre>
 *   C_Dw / (t/c)^(5/3) = F(xi, A (t/c)^(1/3)),    xi = sqrt|M^2 - 1| / (t/c)^(1/3)
 * </pre>
 * with xi negative below M = 1 (USAF DATCOM Section 4.1.5.1, paragraph B, "Wave Drag"). The
 * function is tabulated from DATCOM Figure 4.1.5.1-29, "Transonic zero-lift wing wave drag for
 * unswept wings and round-nose airfoils", whose curves come from Rand RM-604 and the Ames
 * transonic-bump correlation of McDevitt, NACA Report 1253 (rectangular NACA 63A00x wings,
 * t/c 2-10 %). The digitization is of the scanned chart (2464 x 3328 px), read at every 0.1 in
 * xi; reading accuracy is about 0.03 in F or 0.02 in xi on the steep flank. The DATCOM sample
 * problem for the zero-taper wing of NACA TN 3529 (A = 4, NACA 63A006, A (t/c)^(1/3) = 1.568,
 * DATCOM p. 4.1.5.1-9) is reproduced within that accuracy.
 * <p>
 * Two quantities are used by {@link FinSetCalc}:
 * <ul>
 * <li>{@link #riseFactor}: the subsonic flank normalised by its value at M = 1, i.e. how much of
 * the sonic wave drag a fin carries at a subsonic Mach number. It starts where the chart starts
 * (xi = -1.5, the onset of the drag rise, e.g. M 0.83 at t/c 0.05 and M 0.91 at t/c 0.02) and
 * reaches 1 at M = 1.</li>
 * <li>{@link #sonicPlanformCD}: the wave drag at M = 1 of an unswept wing, (t/c)^(5/3) F(0, a).
 * Linear theory, whose value is used above M 1.2, is singular at M = 1 for an unswept edge; the
 * similarity value bounds it there.</li>
 * </ul>
 * Below the lowest tabulated A (t/c)^(1/3) = 0.5 the function is scaled in proportion to
 * A (t/c)^(1/3): slender-wing theory makes the thickness drag of a slender wing proportional to
 * A (t/c)^2 at a given planform shape (the area-rule correlation of Hoerner 1965, Fig. 16-41),
 * i.e. F proportional to A (t/c)^(1/3). Above 4 the chart's last curve is used (the curves
 * have converged there to within 5 %).
 */
public final class TransonicFinWaveDrag {

	/** Tabulated values of A (t/c)^(1/3), the curve labels of DATCOM Fig. 4.1.5.1-29. */
	static final double[] A_TC = { 0.5, 1.0, 1.5, 2.0, 3.0, 4.0 };

	/** Subsonic flank, xi = -1.5 to 0 in steps of 0.1. */
	static final double[] XI_SUB = { -1.5, -1.4, -1.3, -1.2, -1.1, -1.0, -0.9, -0.8, -0.7, -0.6,
			-0.5, -0.4, -0.3, -0.2, -0.1, 0.0 };

	/** F(xi, a) on {@link #XI_SUB}, one row per entry of {@link #A_TC}. */
	static final double[][] F_SUB = {
			{ 0, 0.030, 0.076, 0.123, 0.175, 0.239, 0.317, 0.404, 0.494, 0.572, 0.655, 0.726, 0.783, 0.830, 0.882, 0.920 },
			{ 0, 0.060, 0.150, 0.248, 0.390, 0.567, 0.817, 1.128, 1.478, 1.744, 1.922, 2.044, 2.127, 2.203, 2.281, 2.345 },
			{ 0, 0.070, 0.200, 0.401, 0.696, 1.076, 1.532, 2.037, 2.454, 2.690, 2.849, 2.934, 2.967, 2.998, 3.019, 3.027 },
			{ 0, 0.080, 0.250, 0.503, 0.873, 1.371, 1.977, 2.572, 2.933, 3.141, 3.238, 3.262, 3.278, 3.293, 3.310, 3.320 },
			{ 0, 0.090, 0.290, 0.600, 1.036, 1.704, 2.454, 2.952, 3.254, 3.374, 3.422, 3.443, 3.462, 3.470, 3.480, 3.490 },
			{ 0, 0.090, 0.320, 0.698, 1.255, 1.991, 2.732, 3.195, 3.424, 3.530, 3.561, 3.580, 3.597, 3.609, 3.620, 3.630 },
	};

	/** Supersonic side, xi = 0 to 1.4 in steps of 0.2 (the chart's right edge). */
	static final double[] XI_SUP = { 0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.4 };

	/** F(xi, a) on {@link #XI_SUP}. */
	static final double[][] F_SUP = {
			{ 0.920, 1.000, 1.069, 1.126, 1.171, 1.224, 1.274, 1.320 },
			{ 2.345, 2.461, 2.542, 2.617, 2.672, 2.717, 2.756, 2.775 },
			{ 3.027, 3.058, 3.070, 3.089, 3.106, 3.116, 3.126, 3.135 },
			{ 3.320, 3.334, 3.332, 3.337, 3.340, 3.335, 3.313, 3.284 },
			{ 3.490, 3.497, 3.492, 3.488, 3.470, 3.450, 3.433, 3.409 },
			{ 3.630, 3.631, 3.615, 3.611, 3.602, 3.580, 3.558, 3.525 },
	};

	private static final double[][] SLOPE_SUB = slopes(XI_SUB, F_SUB);
	private static final double[][] SLOPE_SUP = slopes(XI_SUP, F_SUP);

	private TransonicFinWaveDrag() {
	}

	/**
	 * Similarity variable xi = sign(M - 1) sqrt|M^2 - 1| / (t/c)^(1/3).
	 *
	 * @param mach Mach number
	 * @param tau  streamwise thickness ratio t/c (positive)
	 * @return xi, negative below M = 1
	 */
	public static double xi(double mach, double tau) {
		double d = mach * mach - 1.0;
		return Math.signum(d) * Math.sqrt(Math.abs(d)) / Math.cbrt(tau);
	}

	/**
	 * F = C_Dw / (t/c)^(5/3) of DATCOM Fig. 4.1.5.1-29, for an unswept wing.
	 *
	 * @param xi signed similarity variable ({@link #xi})
	 * @param a  A (t/c)^(1/3), A the aspect ratio (two panels)
	 * @return F, zero below the onset of the drag rise; held at the chart's edge above xi = 1.4
	 */
	public static double similarityFunction(double xi, double a) {
		if (!(a > 0) || Double.isNaN(xi)) {
			return 0.0;
		}
		double scale = 1.0;
		double aa = a;
		if (a < A_TC[0]) {
			scale = a / A_TC[0];
			aa = A_TC[0];
		} else if (a > A_TC[A_TC.length - 1]) {
			aa = A_TC[A_TC.length - 1];
		}
		int j = 0;
		while (j < A_TC.length - 2 && aa > A_TC[j + 1]) {
			j++;
		}
		double w = (aa - A_TC[j]) / (A_TC[j + 1] - A_TC[j]);
		double f0 = curve(xi, j);
		double f1 = curve(xi, j + 1);
		return scale * ((1 - w) * f0 + w * f1);
	}

	/**
	 * Fraction of the sonic (M = 1) wave drag carried at a Mach number at or below 1:
	 * F(xi, a) / F(0, a) on the subsonic flank. It is 0 below the onset of the drag rise and 1 at
	 * and above M = 1.
	 *
	 * @param mach Mach number
	 * @param tau  streamwise thickness ratio t/c
	 * @param a    A (t/c)^(1/3)
	 * @return rise factor in [0, 1]
	 */
	public static double riseFactor(double mach, double tau, double a) {
		if (mach >= 1.0) {
			return 1.0;
		}
		if (!(tau > 0) || !(a > 0)) {
			return 0.0;
		}
		double f0 = similarityFunction(0.0, a);
		if (!(f0 > 0)) {
			return 0.0;
		}
		double xi = xi(mach, tau);
		if (xi <= SONIC_FAIRING_XI) {
			return Math.min(Math.max(similarityFunction(xi, a) / f0, 0.0), 1.0);
		}
		// Sonic fairing: a cubic in M from the chart at xi = SONIC_FAIRING_XI (value and slope) to
		// 1 with zero slope at M = 1, the slope clipped to keep it monotone.
		double cbrt = Math.cbrt(tau);
		double mj = Math.sqrt(1.0 - Math.pow(SONIC_FAIRING_XI * cbrt, 2));
		double h = 1.0 - mj;
		double yj = similarityFunction(SONIC_FAIRING_XI, a) / f0;
		double dxi = 1e-4;
		double dFdXi = (similarityFunction(SONIC_FAIRING_XI + dxi, a) - similarityFunction(SONIC_FAIRING_XI - dxi, a))
				/ (2 * dxi * f0);
		// dxi/dM = -M / (xi (t/c)^(2/3)) on the subsonic side
		double mSlope = dFdXi * (-mj / (SONIC_FAIRING_XI * cbrt * cbrt));
		mSlope = Math.min(Math.max(mSlope, 0.0), 3.0 * (1.0 - yj) / h);
		double t = (mach - mj) / h;
		double t2 = t * t;
		double t3 = t2 * t;
		double r = (2 * t3 - 3 * t2 + 1) * yj + (t3 - 2 * t2 + t) * h * mSlope + (-2 * t3 + 3 * t2);
		return Math.min(Math.max(r, 0.0), 1.0);
	}

	/**
	 * Start, in xi, of the sonic fairing of {@link #riseFactor}. The chart is drawn against
	 * sqrt|M^2 - 1|, and its low-aspect-ratio curves cross xi = 0 with a finite slope, which in Mach
	 * is an infinite one at M = 1; transonic theory gives a finite dC_D/dM there (Hoerner 1965,
	 * Eq. 16-26). Over the last half unit of xi (M 0.98 to 1 at t/c 0.05) the rise is therefore
	 * faired in M, C1 at both ends. Welsh's 60 deg delta wings (NACA TN 3650, Fig. 6) rise this
	 * smoothly, and more slowly than the chart, through M 0.975-1.0.
	 */
	static final double SONIC_FAIRING_XI = -0.5;

	/**
	 * Wave drag at M = 1 of an unswept wing of the chart's section family, referenced to the
	 * planform area: (t/c)^(5/3) F(0, a).
	 *
	 * @param tau streamwise thickness ratio t/c
	 * @param a   A (t/c)^(1/3)
	 * @return sonic wave-drag coefficient on the planform area
	 */
	public static double sonicPlanformCD(double tau, double a) {
		if (!(tau > 0)) {
			return 0.0;
		}
		return Math.pow(tau, 5.0 / 3.0) * similarityFunction(0.0, a);
	}

	/** Monotone cubic interpolation of tabulated curve j at xi; constant outside the table. */
	private static double curve(double xi, int j) {
		double[] x;
		double[] y;
		double[] m;
		if (xi <= 0) {
			x = XI_SUB;
			y = F_SUB[j];
			m = SLOPE_SUB[j];
		} else {
			x = XI_SUP;
			y = F_SUP[j];
			m = SLOPE_SUP[j];
		}
		int n = x.length;
		if (xi <= x[0]) {
			return y[0];
		}
		if (xi >= x[n - 1]) {
			return y[n - 1];
		}
		int i = 0;
		while (xi > x[i + 1]) {
			i++;
		}
		double h = x[i + 1] - x[i];
		double t = (xi - x[i]) / h;
		double t2 = t * t;
		double t3 = t2 * t;
		return (2 * t3 - 3 * t2 + 1) * y[i] + (t3 - 2 * t2 + t) * h * m[i]
				+ (-2 * t3 + 3 * t2) * y[i + 1] + (t3 - t2) * h * m[i + 1];
	}

	/**
	 * Fritsch-Carlson monotone tangents; one-sided secants at the end nodes, except a zero slope
	 * at the onset node, where the curves leave the axis tangentially.
	 */
	private static double[][] slopes(double[] x, double[][] y) {
		double[][] out = new double[y.length][];
		for (int k = 0; k < y.length; k++) {
			int n = x.length;
			double[] d = new double[n - 1];
			for (int i = 0; i < n - 1; i++) {
				d[i] = (y[k][i + 1] - y[k][i]) / (x[i + 1] - x[i]);
			}
			double[] m = new double[n];
			m[0] = (y[k][0] == 0.0) ? 0.0 : d[0];
			m[n - 1] = d[n - 2];
			for (int i = 1; i < n - 1; i++) {
				if (d[i - 1] * d[i] <= 0) {
					m[i] = 0.0;
				} else {
					double w1 = 2 * (x[i + 1] - x[i]) + (x[i] - x[i - 1]);
					double w2 = (x[i + 1] - x[i]) + 2 * (x[i] - x[i - 1]);
					m[i] = (w1 + w2) / (w1 / d[i - 1] + w2 / d[i]);
				}
			}
			out[k] = m;
		}
		return out;
	}
}
