package info.openrocket.core.aerodynamics.barrowman;

import info.openrocket.core.util.MathUtil;

/**
 * Supersonic normal-force slope and center of pressure of a nose followed by a cylindrical
 * afterbody, from the USAF Stability and Control DATCOM (Finck 1978), Section 4.2.1.1
 * figures 4.2.1.1-21a (ogive-cylinders) and 4.2.1.1-21b (cone-cylinders), and Section
 * 4.2.2.1 figures 4.2.2.1-23a and 4.2.2.1-23b. The charts correlate wind-tunnel data for
 * ogive- and cone-cylinders at M 1.3 to 5 against beta / f_N and f_A / f_N (nose and
 * afterbody fineness ratios).
 * <p>
 * Slender-body theory gives the nose CN_alpha = 2 at its own center of pressure and no lift
 * on the cylinder. At supersonic speed the nose flow field carries lift onto the afterbody,
 * so CN_alpha rises above 2 by up to about 1.3 and its center of pressure moves aft onto the
 * cylinder; both depend on beta / f_N. The charts start at beta / f_N = 0.4; below that the
 * values are interpolated linearly to the slender-body limit at beta = 0, as DATCOM directs
 * ("faired out smoothly in the transonic range"). The afterbody parameter is limited to the
 * charted f_A / f_N &lt;= 2, beyond which the charts change little.
 * <p>
 * The tables are read from the DATCOM figures (paper/data/pdf, Section 4); CN_alpha is based
 * on the cylinder cross-section area, and the center of pressure is a fraction of the length
 * l_N + l_A measured from the nose tip.
 */
public final class NoseCylinderSupersonicLift {

	private NoseCylinderSupersonicLift() {
	}

	/** Largest charted afterbody-to-nose fineness ratio. */
	static final double MAX_AFTERBODY_RATIO = 2.0;

	/** beta / f_N stations of the CN_alpha charts. */
	private static final double[] CNA_T = { 0.449, 0.55, 0.65, 0.75, 0.85, 0.95, 1.05, 1.176, 1.337, 1.546,
			1.832, 1.992 };
	private static final double[] CNA_R = { 0, 0.4, 0.8, 1.2, 2.0 };
	/** Figure 4.2.1.1-21a, ogive-cylinders, CN_alpha per radian; rows are f_A / f_N. */
	private static final double[][] OGIVE_CNA = {
			{ 2.48, 2.45, 2.41, 2.36, 2.32, 2.26, 2.21, 2.12, 2.05, 1.97, 1.88, 1.84 },
			{ 2.77, 2.77, 2.76, 2.75, 2.73, 2.71, 2.67, 2.61, 2.53, 2.45, 2.35, 2.31 },
			{ 2.77, 2.84, 2.88, 2.91, 2.93, 2.94, 2.94, 2.89, 2.84, 2.75, 2.64, 2.57 },
			{ 2.78, 2.88, 2.95, 3.02, 3.06, 3.10, 3.11, 3.10, 3.04, 2.94, 2.81, 2.72 },
			{ 2.86, 2.97, 3.04, 3.10, 3.17, 3.22, 3.26, 3.27, 3.23, 3.13, 2.94, 2.85 },
	};
	/** Figure 4.2.1.1-21b, cone-cylinders, CN_alpha per radian; rows are f_A / f_N. */
	private static final double[][] CONE_CNA = {
			{ 1.93, 1.89, 1.86, 1.84, 1.84, 1.84, 1.84, 1.84, 1.84, 1.84, 1.84, 1.84 },
			{ 2.58, 2.56, 2.53, 2.49, 2.45, 2.40, 2.35, 2.34, 2.33, 2.33, 2.34, 2.34 },
			{ 2.77, 2.79, 2.80, 2.82, 2.82, 2.79, 2.76, 2.75, 2.75, 2.75, 2.75, 2.75 },
			{ 2.86, 2.91, 2.97, 3.02, 3.05, 3.07, 3.06, 3.05, 3.04, 3.02, 3.00, 2.99 },
			{ 2.90, 2.96, 3.09, 3.17, 3.22, 3.25, 3.25, 3.26, 3.28, 3.29, 3.31, 3.31 },
	};

	/** beta / f_N stations of the center-of-pressure charts. */
	private static final double[] CP_T = { 0.449, 0.549, 0.650, 0.750, 0.849, 0.949, 1.054, 1.179, 1.335, 1.515 };
	private static final double[] OGIVE_CP_R = { 0, 0.4, 0.8, 1.2, 1.6, 2.0 };
	/** Figure 4.2.2.1-23a, ogive-cylinders, x_cp / (l_N + l_A); rows are f_A / f_N. */
	private static final double[][] OGIVE_CP = {
			{ 0.540, 0.538, 0.537, 0.535, 0.531, 0.529, 0.525, 0.521, 0.514, 0.508 },
			{ 0.424, 0.429, 0.435, 0.440, 0.443, 0.446, 0.455, 0.460, 0.462, 0.463 },
			{ 0.357, 0.367, 0.374, 0.383, 0.391, 0.397, 0.406, 0.412, 0.418, 0.423 },
			{ 0.304, 0.314, 0.324, 0.335, 0.345, 0.355, 0.362, 0.372, 0.381, 0.389 },
			{ 0.256, 0.268, 0.280, 0.292, 0.304, 0.315, 0.328, 0.338, 0.348, 0.361 },
			{ 0.218, 0.231, 0.245, 0.257, 0.270, 0.282, 0.296, 0.307, 0.321, 0.335 },
	};
	private static final double[] CONE_CP_R = { 0, 0.5, 1.0, 2.0 };
	/**
	 * Figure 4.2.2.1-23b, cone-cylinders, x_cp / (l_N + l_A); rows are f_A / f_N. The
	 * f_A / f_N = 2 curve starts at beta / f_N = 0.5 and its first entry is extended from there.
	 */
	private static final double[][] CONE_CP = {
			{ 0.667, 0.667, 0.667, 0.667, 0.667, 0.667, 0.667, 0.667, 0.667, 0.667 },
			{ 0.545, 0.551, 0.551, 0.551, 0.551, 0.550, 0.549, 0.546, 0.543, 0.540 },
			{ 0.414, 0.430, 0.443, 0.454, 0.463, 0.469, 0.472, 0.472, 0.469, 0.464 },
			{ 0.259, 0.276, 0.293, 0.310, 0.327, 0.342, 0.355, 0.372, 0.383, 0.392 },
	};

	/**
	 * Normal-force slope and center of pressure of the nose-cylinder.
	 *
	 * @param beta             sqrt(M^2 - 1), &gt;= 0
	 * @param noseFineness     f_N = l_N / d
	 * @param afterbodyRatio   f_A / f_N
	 * @param cone             true for the cone-cylinder chart, false for the ogive-cylinder chart
	 * @param slenderCPFraction slender-body center of pressure of the nose as a fraction of
	 *                          l_N + l_A, the limit at beta = 0
	 * @return {CN_alpha per radian on the cylinder area, x_cp / (l_N + l_A)}
	 */
	public static double[] evaluate(double beta, double noseFineness, double afterbodyRatio, boolean cone,
			double slenderCPFraction) {
		double r = MathUtil.clamp(afterbodyRatio, 0, MAX_AFTERBODY_RATIO);
		double t = noseFineness > 0 ? Math.max(beta, 0) / noseFineness : 0;
		double[][] cnaTable = cone ? CONE_CNA : OGIVE_CNA;
		double[][] cpTable = cone ? CONE_CP : OGIVE_CP;
		double[] cpR = cone ? CONE_CP_R : OGIVE_CP_R;

		double cna = bilinear(CNA_T, CNA_R, cnaTable, Math.max(t, CNA_T[0]), r);
		double cp = bilinear(CP_T, cpR, cpTable, Math.max(t, CP_T[0]), r);
		if (t < CNA_T[0]) {
			double f = t / CNA_T[0];
			cna = 2 + f * (cna - 2);
		}
		if (t < CP_T[0]) {
			double f = t / CP_T[0];
			cp = slenderCPFraction + f * (cp - slenderCPFraction);
		}
		return new double[] { cna, cp };
	}

	private static double bilinear(double[] xs, double[] ys, double[][] table, double x, double y) {
		int i = bracket(xs, x);
		int j = bracket(ys, y);
		double tx = MathUtil.clamp((x - xs[i]) / (xs[i + 1] - xs[i]), 0, 1);
		double ty = MathUtil.clamp((y - ys[j]) / (ys[j + 1] - ys[j]), 0, 1);
		double a = table[j][i] + tx * (table[j][i + 1] - table[j][i]);
		double b = table[j + 1][i] + tx * (table[j + 1][i + 1] - table[j + 1][i]);
		return a + ty * (b - a);
	}

	private static int bracket(double[] xs, double x) {
		for (int i = 0; i < xs.length - 2; i++) {
			if (x < xs[i + 1]) {
				return i;
			}
		}
		return xs.length - 2;
	}
}
