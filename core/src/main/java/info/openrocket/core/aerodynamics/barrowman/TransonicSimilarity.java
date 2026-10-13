package info.openrocket.core.aerodynamics.barrowman;

/**
 * ESDU transonic similarity rule for fin CNa.
 * Collapses fin aerodynamic data onto a universal curve using the von Karman
 * transonic similarity parameter K_trans = (M^2 - 1) / (t/c)^(2/3).
 * <p>
 * {@link #computeKTrans} can form the parameter in the plane normal to a sweep line
 * (simple-sweep theory, R.T. Jones, NACA Report 863): the normal Mach number is
 * M cos(Lambda) and the normal-section thickness ratio is (t/c) / cos(Lambda),
 * because the chord measured normal to the sweep line is c cos(Lambda). That is the
 * right form for an infinite swept wing. For a fin of finite span, the 3-D similarity
 * rules (Spreiter, NACA Report 1153) keep K_trans in freestream terms (sweep = 0 here)
 * and carry sweep through {@link #computeCNaPeak(double, double, double)}.
 */
public class TransonicSimilarity {

	// Universal function h(K_trans) - peak at K_trans ≈ 0 (M ≈ 1)
	private static final double[] K_TRANS_POINTS = { -2.0, -1.0, -0.5, 0.0, 0.5, 1.0, 2.0, 3.0 };
	private static final double[] H_VALUES =       {  0.70, 0.85, 0.93, 1.00, 0.97, 0.90, 0.75, 0.62 };

	/** Lower edge of the tabulated similarity regime. */
	public static final double K_MIN = -2.0;
	/** Upper edge of the tabulated similarity regime. */
	public static final double K_MAX = 3.0;

	/*
	 * Weight of the similarity model against linear theory (see regimeWeight). It rises over
	 * the subsonic flank, K -2..0, and falls from K 2 to K 8. Both fades are wide in Mach on
	 * purpose: the universal curve and the Barrowman/Busemann values differ by up to ~30% at
	 * the regime edges, and a fade spanning only 0.5 in K_trans is a few hundredths of Mach
	 * for a thin fin, which is a step to a trajectory integrator. Beyond K = 3 the curve is
	 * held at its last tabulated value; it only serves there as a bridge that fades out.
	 */
	private static final double K_RISE_START = K_MIN;
	private static final double K_RISE_FULL = 0.0;
	private static final double K_FALL_START = 0.0;
	private static final double K_FALL_ZERO = 8.0;

	/** Monotone cubic tangents of H_VALUES (zero at the ends), so h(K) is C1 everywhere. */
	private static final double[] H_SLOPES = monotoneSlopes(K_TRANS_POINTS, H_VALUES);

	/**
	 * Compute the transonic similarity parameter.
	 * @param mach Mach number
	 * @param thicknessRatio streamwise fin thickness-to-chord ratio (t/c)
	 * @param sweepAngle sweep angle of the reference line (radians); 0 for freestream terms
	 * @return K_trans formed from the sweep-normal Mach and thickness ratio
	 */
	public static double computeKTrans(double mach, double thicknessRatio, double sweepAngle) {
		double cosSweep = Math.max(Math.cos(sweepAngle), 1e-6);
		double mEff = mach * cosSweep;
		if (thicknessRatio < 1e-6) return (mEff > 1.0) ? 100 : -100;
		double tcNormal = thicknessRatio / cosSweep;
		return (mEff * mEff - 1.0) / Math.pow(tcNormal, 2.0 / 3.0);
	}

	/**
	 * Compute the universal curve h(K_trans) by monotone cubic interpolation of the
	 * tabulated points, which keeps h and dh/dK continuous; constant outside the table.
	 * @param kTrans the transonic similarity parameter
	 * @return h value in [0, 1]
	 */
	public static double universalCurve(double kTrans) {
		int n = K_TRANS_POINTS.length;
		if (kTrans <= K_TRANS_POINTS[0]) return H_VALUES[0];
		if (kTrans >= K_TRANS_POINTS[n - 1]) return H_VALUES[n - 1];
		int i = 0;
		while (kTrans > K_TRANS_POINTS[i + 1]) {
			i++;
		}
		double dk = K_TRANS_POINTS[i + 1] - K_TRANS_POINTS[i];
		double t = (kTrans - K_TRANS_POINTS[i]) / dk;
		double t2 = t * t;
		double t3 = t2 * t;
		return (2 * t3 - 3 * t2 + 1) * H_VALUES[i]
				+ (t3 - 2 * t2 + t) * dk * H_SLOPES[i]
				+ (-2 * t3 + 3 * t2) * H_VALUES[i + 1]
				+ (t3 - t2) * dk * H_SLOPES[i + 1];
	}

	/**
	 * Peak lift-curve slope at M = 1 of a fin of given aspect ratio and sweep: the
	 * Helmbold-Diederich formula (USAF DATCOM 4.1.3.2, Eq. 4.1.3.2-a) at beta = 0,
	 * CLa = 2 pi A / (2 + sqrt(4 + A^2 tan^2(Lambda_c/2))). For an unswept fin this is the
	 * sonic slender-wing value pi A / 2, the limit the Barrowman subsonic formula approaches.
	 * <p>
	 * The thickness ratio no longer scales the peak: the former factor
	 * 1 + 2.5 t/c + 8 (t/c)^2 had no source, raised the peak by up to 40% for thick fins,
	 * and moved it away from the subsonic value it has to join. Thickness enters the model
	 * through K_trans.
	 *
	 * @param aspectRatio fin aspect ratio
	 * @param thicknessRatio t/c (not used; see above)
	 * @param cosMidchordSweep cosine of the mid-chord sweep angle
	 * @return peak CNa per unit fin area
	 */
	public static double computeCNaPeak(double aspectRatio, double thicknessRatio, double cosMidchordSweep) {
		double c = Math.min(Math.max(cosMidchordSweep, 1e-6), 1.0);
		double tan2 = (1.0 - c * c) / (c * c);
		return 2 * Math.PI * aspectRatio / (2 + Math.sqrt(4 + aspectRatio * aspectRatio * tan2));
	}

	/**
	 * Peak CNa of an unswept fin; see {@link #computeCNaPeak(double, double, double)}.
	 * @param aspectRatio fin aspect ratio
	 * @param thicknessRatio t/c
	 * @return peak CNa per unit fin area
	 */
	public static double computeCNaPeak(double aspectRatio, double thicknessRatio) {
		return computeCNaPeak(aspectRatio, thicknessRatio, 1.0);
	}

	/**
	 * Check if K_trans lies in the tabulated similarity regime [-2, +3].
	 * @param kTrans the transonic similarity parameter
	 * @return true if in the transonic similarity regime
	 */
	public static boolean isInTransonicRegime(double kTrans) {
		return kTrans >= K_MIN && kTrans <= K_MAX;
	}

	/**
	 * Onset weight of the similarity model on the subsonic flank: 0 for K_trans &lt;= -2,
	 * 1 for K_trans &gt;= 0, smoothstep (C1) in between.
	 * @param kTrans the transonic similarity parameter
	 * @return weight in [0, 1]
	 */
	public static double onsetWeight(double kTrans) {
		return smoothstep((kTrans - K_RISE_START) / (K_RISE_FULL - K_RISE_START));
	}

	/**
	 * Decay weight of the similarity model on the supersonic side: 1 for
	 * K_trans &lt;= K_FALL_START, 0 for K_trans &gt;= 8, smoothstep (C1) in between.
	 * @param kTrans the transonic similarity parameter
	 * @return weight in [0, 1]
	 */
	public static double decayWeight(double kTrans) {
		return smoothstep((K_FALL_ZERO - kTrans) / (K_FALL_ZERO - K_FALL_START));
	}

	/** Clamped cubic smoothstep on [0,1]. */
	static double smoothstep(double t) {
		double x = Math.min(Math.max(t, 0.0), 1.0);
		return x * x * (3.0 - 2.0 * x);
	}

	/**
	 * Fritsch-Carlson monotone tangents (weighted harmonic mean at interior nodes), with
	 * zero slope at the end nodes so the curve joins its constant extrapolation smoothly.
	 */
	private static double[] monotoneSlopes(double[] x, double[] y) {
		int n = x.length;
		double[] delta = new double[n - 1];
		for (int i = 0; i < n - 1; i++) {
			delta[i] = (y[i + 1] - y[i]) / (x[i + 1] - x[i]);
		}
		double[] m = new double[n];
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
