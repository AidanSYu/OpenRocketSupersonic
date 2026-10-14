package info.openrocket.core.aerodynamics;

import static info.openrocket.core.models.atmosphere.AtmosphericConditions.GAMMA;

import info.openrocket.core.util.MathUtil;

/**
 * Base drag of a two-dimensional blunt base, such as the blunt trailing edge of a fin: the
 * base drag coefficient -Cp_b on the trailing-edge base area (span x base height h).
 * <p>
 * A two-dimensional base behaves very differently from the base of a body of revolution
 * ({@link BarrowmanDragCalculator#calculateBaseCD(double)}). Subsonically the wake forms a
 * vortex street; supersonically the planar wake turns through the full expansion at the
 * corner. In both regimes the base suction is two to three times that of a body of revolution
 * at the same Mach number (Chapman, NACA RM A51J25, 1951, p. 17: "at a Mach number of 1.2 ...
 * the base drag per unit base area of an airfoil is over two times that of a body of
 * revolution"; Morrow &amp; Katz, NACA TN 3548, Fig. 6, at M 0.6-1.6).
 * <p>
 * The law, all constants taken from the sources named:
 * <pre>
 *   C_DB = R(M) [1 - a(M) (1 - f_v)] - dP(M, X) * 2 / (gamma M^2)
 * </pre>
 * <ul>
 * <li>R(M), the base drag of a straight (parallel-sided) blunt section whose turbulent
 * boundary layer is thin against the base: up to M 1.2 the faired flight curve of Morrow &amp;
 * Katz, NACA TN 3548 (1955), Fig. 6 (6% slab wing, aspect ratio 2.7, R_c = 2.8-9.8 x 10^6);
 * from M 1.3 the turbulent correlation of Chapman, NACA RM A51J25 (1951), Fig. 7, pb/p'
 * against Mach number for straight, wedge and cut-off sections (the same data as Chapman,
 * Wimbrow &amp; Kester, NACA Report 1109, and Love, NACA RM L53C02 Fig. 5). Both agree within
 * 3% where they overlap (M 1.3-1.6). The sharp sonic spike of TN 3548 (-Cp_b 0.83 at M 0.98)
 * is represented by its faired value at M 1.0 (0.77), in line with the turbulent maxima of
 * Hoerner, "Fluid-Dynamic Drag" (1965), Fig. 16-11 (0.75-0.80 at M 1.0). Above M 4 the
 * pressure ratio is held at its M 4 value, so the coefficient keeps the vacuum's 1/M^2
 * decay.</li>
 * <li>f_v, the subsonic boundary-layer factor: Hoerner (1965) Eq. 3-39, C_DB = 0.135 /
 * C_fB^(1/3) for blunt trailing edges shedding a vortex street (Fig. 3-39), with
 * C_fB the viscous drag of the section ahead of the base on the base area, divided by the
 * thin-layer level R(0.6) of TN 3548 and capped at 1. TN 3548's own subsonic level
 * corresponds to C_fB = 0.015, a largely laminar layer, which is how Hoerner reads those
 * flights (p. 3-22: the high-subsonic results of NACA RM L50E19a "correlate ... only if
 * assuming that their skin-friction drag is, at least to a larger part, laminar").</li>
 * <li>a(M) = 1 to M 0.95 (the end of the TN 3548 subsonic plateau), falling with a smoothstep
 * to 0 at M 1.3, the Mach number below which Hoerner (Fig. 16-12) finds the planar base no
 * longer following the supersonic (Korst) mechanism. Above it the turbulent base pressure is
 * insensitive to the boundary layer at M 1.5 (Report 1109, Fig. 8(a)).</li>
 * <li>dP, the supersonic boundary-layer correction of Report 1109, Fig. 8: the base pressure
 * ratio pb/p_inf rises linearly with X = c / (h Re_c^(1/5)), a parameter proportional to the
 * ratio of turbulent boundary-layer thickness to base height, with slopes 0.0072, 0.0237 and
 * 0.0618 per unit X at M 1.5, 2.0 and 3.1; dP = 0.0346 (M - 1.32) (X - 0.5), with M held to
 * the tested 1.32-3.1 and X to the tested 0.5-4.5. X = 0.5 is the thin-layer reference of
 * R(M).</li>
 * </ul>
 * The result lies between zero and the vacuum limit 2 / (gamma M^2) (Hoerner p. 16-6).
 */
public final class TwoDimensionalBaseDrag {

	/** Hoerner (1965) Eq. 3-39 constant, blunt trailing edges with a vortex street. */
	static final double HOERNER_TE_CONSTANT = 0.135;

	/** End of the subsonic plateau of TN 3548 Fig. 6, where the boundary-layer factor starts to fade. */
	static final double SUBSONIC_FACTOR_END_LOW = 0.95;
	/** Hoerner Fig. 16-12: the supersonic (Korst) mechanism holds from about M 1.3. */
	static final double SUBSONIC_FACTOR_END_HIGH = 1.3;

	/** Report 1109 Fig. 8: slope d(pb/p_inf)/dX = BL_SLOPE (M - BL_SLOPE_MACH). */
	static final double BL_SLOPE = 0.0346;
	static final double BL_SLOPE_MACH = 1.32;
	/** Highest Mach number tested in Report 1109 Fig. 8. */
	static final double BL_SLOPE_MACH_MAX = 3.1;
	/** Range of X = c / (h Re^(1/5)) covered by Report 1109 Fig. 8. */
	static final double X_MIN = 0.5;
	static final double X_MAX = 4.5;

	/** Mach numbers of the thin-layer reference curve R(M). */
	private static final double[] MACH = {
			0.625, 0.70, 0.80, 0.90, 0.95, 1.00, 1.05, 1.10, 1.20,
			1.30, 1.40, 1.50, 1.60, 1.80, 2.00, 2.25, 2.50, 2.75, 3.00, 3.50, 4.00 };

	/** -Cp_b of the TN 3548 faired curve (Fig. 6), M 0.625-1.2. */
	private static final double[] TN3548_CPB = {
			0.546, 0.562, 0.574, 0.582, 0.593, 0.769, 0.659, 0.593, 0.475 };

	/** pb/p' of the Chapman RM A51J25 Fig. 7 curve, M 1.3-4.0. */
	private static final double[] CHAPMAN_PB_RATIO = {
			0.537, 0.517, 0.493, 0.466, 0.413, 0.365, 0.316, 0.276, 0.244, 0.221, 0.202, 0.199 };

	private static final double[] REFERENCE;
	private static final double[] SLOPES;

	static {
		REFERENCE = new double[MACH.length];
		for (int i = 0; i < MACH.length; i++) {
			if (i < TN3548_CPB.length) {
				REFERENCE[i] = TN3548_CPB[i];
			} else {
				REFERENCE[i] = (1.0 - CHAPMAN_PB_RATIO[i - TN3548_CPB.length]) * vacuum(MACH[i]);
			}
		}
		SLOPES = monotoneSlopes(MACH, REFERENCE);
		// Match the flat extension below M 0.625 and the held pressure ratio above M 4 (whose
		// coefficient falls as 1/M^2), so the curve is C1 at both ends.
		int n = MACH.length;
		SLOPES[0] = 0.0;
		SLOPES[n - 1] = -2.0 * REFERENCE[n - 1] / MACH[n - 1];
	}

	private TwoDimensionalBaseDrag() {
	}

	/**
	 * Base drag coefficient of a two-dimensional blunt base, on the base area.
	 *
	 * @param mach freestream Mach number
	 * @param cfB  viscous drag of the surfaces ahead of the base on the base area
	 *             (Hoerner's C_fB); 0 or NaN for a thin boundary layer
	 * @param x    c / (h Re_c^(1/5)), Chapman's boundary-layer thickness parameter; NaN for
	 *             the thin-layer reference
	 * @return -Cp_b, between 0 and the vacuum limit
	 */
	public static double baseDragCoefficient(double mach, double cfB, double x) {
		double fv = subsonicBoundaryLayerFactor(cfB);
		double a = 1.0 - smoothstep((mach - SUBSONIC_FACTOR_END_LOW)
				/ (SUBSONIC_FACTOR_END_HIGH - SUBSONIC_FACTOR_END_LOW));
		double cd = referenceCurve(mach) * (1.0 - a * (1.0 - fv));
		if (mach > BL_SLOPE_MACH) {
			cd = Math.min(cd - supersonicPressureRise(mach, x) * vacuum(mach), vacuum(mach));
		}
		return Math.max(cd, 0.0);
	}

	/**
	 * Thin-boundary-layer reference R(M) (TN 3548 to M 1.2, Chapman RM A51J25 Fig. 7 from
	 * M 1.3), interpolated by monotone cubic Hermite (Fritsch-Carlson), so it is C1 and does not
	 * overshoot the data. Held at the M 0.625 value below; above M 4 the pressure ratio is held.
	 */
	static double referenceCurve(double mach) {
		int n = MACH.length;
		if (mach <= MACH[0]) {
			return REFERENCE[0];
		}
		if (mach >= MACH[n - 1]) {
			return (1.0 - CHAPMAN_PB_RATIO[CHAPMAN_PB_RATIO.length - 1]) * vacuum(mach);
		}
		int i = 0;
		while (mach > MACH[i + 1]) {
			i++;
		}
		double h = MACH[i + 1] - MACH[i];
		double t = (mach - MACH[i]) / h;
		double t2 = t * t;
		double t3 = t2 * t;
		return (2 * t3 - 3 * t2 + 1) * REFERENCE[i]
				+ (t3 - 2 * t2 + t) * h * SLOPES[i]
				+ (-2 * t3 + 3 * t2) * REFERENCE[i + 1]
				+ (t3 - t2) * h * SLOPES[i + 1];
	}

	/**
	 * Hoerner Eq. 3-39 relative to the thin-layer level of the reference curve:
	 * min(1, 0.135 C_fB^(-1/3) / R(0.625)). A non-positive or unknown C_fB is a thin layer.
	 */
	static double subsonicBoundaryLayerFactor(double cfB) {
		if (!(cfB > 0)) {
			return 1.0;
		}
		return Math.min(1.0, HOERNER_TE_CONSTANT / Math.cbrt(cfB) / REFERENCE[0]);
	}

	/** Report 1109 Fig. 8 rise of pb/p_inf with the boundary-layer parameter X. */
	static double supersonicPressureRise(double mach, double x) {
		if (Double.isNaN(x) || mach <= BL_SLOPE_MACH) {
			return 0.0;
		}
		double slope = BL_SLOPE * (Math.min(mach, BL_SLOPE_MACH_MAX) - BL_SLOPE_MACH);
		return slope * (MathUtil.clamp(x, X_MIN, X_MAX) - X_MIN);
	}

	/** Vacuum base drag 2 / (gamma M^2) (Hoerner 1965 p. 16-6 Eq. 10). */
	static double vacuum(double mach) {
		return 2.0 / (GAMMA * mach * mach);
	}

	private static double smoothstep(double t) {
		double x = MathUtil.clamp(t, 0.0, 1.0);
		return x * x * (3.0 - 2.0 * x);
	}

	/** Fritsch-Carlson monotone slopes for cubic Hermite interpolation. */
	private static double[] monotoneSlopes(double[] x, double[] y) {
		int n = x.length;
		double[] delta = new double[n - 1];
		for (int i = 0; i < n - 1; i++) {
			delta[i] = (y[i + 1] - y[i]) / (x[i + 1] - x[i]);
		}
		double[] m = new double[n];
		m[0] = delta[0];
		m[n - 1] = delta[n - 2];
		for (int i = 1; i < n - 1; i++) {
			if (delta[i - 1] * delta[i] <= 0) {
				m[i] = 0.0;
			} else {
				double w1 = 2 * (x[i + 1] - x[i]) + (x[i] - x[i - 1]);
				double w2 = (x[i + 1] - x[i]) + 2 * (x[i] - x[i - 1]);
				m[i] = (w1 + w2) / (w1 / delta[i - 1] + w2 / delta[i]);
			}
		}
		return m;
	}
}
