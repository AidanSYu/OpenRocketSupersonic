package info.openrocket.core.aerodynamics.barrowman;

import java.util.function.DoubleUnaryOperator;

import info.openrocket.core.aerodynamics.shocks.PrandtlMeyerExpansion;
import info.openrocket.core.rocketcomponent.SymmetricComponent;
import info.openrocket.core.util.MathUtil;

/**
 * Supersonic turbulent base pressure behind a boattail, from the base pressure of a cylinder.
 * <p>
 * In the Chapman-Korst picture of a turbulent near wake (Korst, J. Appl. Mech. 23, 1956; Chapman, NACA
 * Report 1051) the separated flow expands at the base corner and closes on the axis at an angle set by the
 * approach Mach number. On a cylinder the flow arrives parallel to the axis, so its whole closure angle
 * delta(M) is the Prandtl-Meyer turn at the corner, and the measured cylinder base pressure gives it:
 * delta = nu(M_b) - nu(M), p_b / p from M to M_b isentropic (9 deg at M 2, 11 deg at M 3). Behind a boattail
 * the flow already converges at the boattail angle, so the corner turns it by only delta(M_1) - theta, from
 * the local Mach number and pressure at the end of the boattail. There is no constant beyond those of the
 * cylinder law.
 * <p>
 * p_1 is tabulated from Euler solutions of conical boattails behind an ogive-cylinder
 * (scripts/numerical-wind-tunnel/run_boattails.py, paper/data/csv/nwt_conical_boattails.csv); a vanishingly
 * short boattail is a two-dimensional Prandtl-Meyer turn. M_1 is isentropic from the free stream. A curved
 * boattail takes the values of the cone of its aft-end angle and diameter ratio. Past 15 deg, the steepest boattail in the data, the flow separates ahead of the base: the
 * ratio is held and returned to 1 (the base of a cylinder) at 30 deg.
 * <p>
 * Checked against 25 measured points of Love, NACA RM L53C02 Figs. 23-26 (boattails of 2.5-15 deg at M 1.91,
 * 2.9 and 3.24, and the RM-10 at M 1.48-2.41): {@code BoattailBasePressureTest}.
 */
public final class BoattailBasePressure {

	/** Steepest boattail (deg) of the base-pressure data; the ratio is held beyond it. */
	static final double MAX_ANGLE_DEG = 15.0;
	/** Boattail angle (deg) at which the flow is taken as separated along the whole boattail. */
	static final double SEPARATED_ANGLE_DEG = 30.0;
	/** Lowest Mach number of the cylinder base-pressure law. */
	static final double MIN_MACH = 1.5;

	private static final double GAMMA = 1.4;
	/** Prandtl-Meyer function at M 50, where the pressure is within 1e-8 of vacuum: the largest turn evaluated. */
	private static final double MAX_NU = PrandtlMeyerExpansion.nu(50);
	private static final double BETA_MIN = Math.sqrt(MIN_MACH * MIN_MACH - 1);
	private static final double BETA_MAX = 10.0;
	private static final int POINTS = 36;

	/** Grid of {@link #END_CP}: Mach number, boattail angle (deg), base / fore diameter ratio. */
	private static final double[] CP_MACH = { 1.5, 1.75, 2, 2.5, 3, 4, 5, 7, 10 };
	private static final double[] CP_ANGLE = { 2.5, 5, 7.5, 10, 15 };
	private static final double[] CP_DIAMETER = { 0.35, 0.5, 0.6, 0.7, 0.8 };
	/** Surface pressure coefficient at the aft end of a conical boattail [Mach][angle][diameter ratio]. */
	private static final double[][][] END_CP = {
			{ { 0.0073, 0.0032, -0.0018, -0.0077, -0.0167 }, { 0.0191, -0.0004, -0.0148, -0.0343, -0.0600 }, { 0.0256, -0.0148, -0.0441, -0.0770, -0.1135 }, { 0.0224, -0.0428, -0.0851, -0.1269, -0.1697 }, { -0.0204, -0.1240, -0.1810, -0.2312, -0.2751 } },
			{ { 0.0060, 0.0007, -0.0024, -0.0080, -0.0175 }, { 0.0141, -0.0045, -0.0187, -0.0350, -0.0558 }, { 0.0133, -0.0227, -0.0473, -0.0733, -0.0997 }, { 0.0030, -0.0511, -0.0834, -0.1138, -0.1432 }, { -0.0460, -0.1226, -0.1614, -0.1944, -0.2227 } },
			{ { 0.0054, 0.0006, -0.0038, -0.0093, -0.0172 }, { 0.0097, -0.0076, -0.0207, -0.0350, -0.0518 }, { 0.0050, -0.0273, -0.0476, -0.0683, -0.0888 }, { -0.0092, -0.0537, -0.0793, -0.1028, -0.1238 }, { -0.0579, -0.1154, -0.1436, -0.1675, -0.1891 } },
			{ { 0.0041, -0.0015, -0.0053, -0.0099, -0.0167 }, { 0.0034, -0.0118, -0.0223, -0.0327, -0.0447 }, { -0.0055, -0.0303, -0.0456, -0.0594, -0.0718 }, { -0.0218, -0.0531, -0.0703, -0.0843, -0.0968 }, { -0.0645, -0.0992, -0.1159, -0.1286, -0.1372 } },
			{ { 0.0038, -0.0012, -0.0060, -0.0099, -0.0159 }, { -0.0003, -0.0134, -0.0221, -0.0302, -0.0392 }, { -0.0115, -0.0309, -0.0419, -0.0517, -0.0603 }, { -0.0269, -0.0495, -0.0615, -0.0706, -0.0799 }, { -0.0630, -0.0849, -0.0944, -0.1027, -0.1032 } },
			{ { 0.0007, -0.0040, -0.0072, -0.0103, -0.0142 }, { -0.0046, -0.0156, -0.0201, -0.0252, -0.0308 }, { -0.0164, -0.0281, -0.0349, -0.0401, -0.0447 }, { -0.0292, -0.0416, -0.0471, -0.0516, -0.0551 }, { -0.0522, -0.0617, -0.0658, -0.0680, -0.0770 } },
			{ { 0.0002, -0.0047, -0.0063, -0.0097, -0.0118 }, { -0.0078, -0.0140, -0.0179, -0.0214, -0.0241 }, { -0.0170, -0.0246, -0.0282, -0.0310, -0.0337 }, { -0.0263, -0.0332, -0.0363, -0.0390, -0.0406 }, { -0.0413, -0.0457, -0.0473, -0.0498, -0.0430 } },
			{ { -0.0019, -0.0046, -0.0061, -0.0077, -0.0093 }, { -0.0079, -0.0118, -0.0136, -0.0152, -0.0164 }, { -0.0144, -0.0177, -0.0191, -0.0204, -0.0217 }, { -0.0194, -0.0219, -0.0232, -0.0235, -0.0235 }, { -0.0256, -0.0264, -0.0277, -0.0261, -0.0290 } },
			{ { -0.0024, -0.0040, -0.0047, -0.0055, -0.0062 }, { -0.0065, -0.0081, -0.0088, -0.0094, -0.0096 }, { -0.0097, -0.0108, -0.0114, -0.0116, -0.0118 }, { -0.0118, -0.0126, -0.0127, -0.0130, -0.0136 }, { -0.0143, -0.0143, -0.0143, -0.0143, -0.0143 } }
	};

	/** Ratio of the base pressure coefficient to that of a cylinder, at equal steps of ln(beta). */
	private final double[] ratio = new double[POINTS];

	/**
	 * @param boattail       the contracting transition
	 * @param cylinderBaseCD base drag coefficient -Cp_b of a cylinder against Mach number (M at least 1.5)
	 */
	public BoattailBasePressure(SymmetricComponent boattail, DoubleUnaryOperator cylinderBaseCD) {
		double length = boattail.getLength();
		double angle = Math.atan2(boattail.getRadius(0.98 * length) - boattail.getRadius(length), 0.02 * length);
		double diameterRatio = boattail.getAftRadius() / boattail.getForeRadius();
		for (int i = 0; i < POINTS; i++) {
			double beta = BETA_MIN * Math.pow(BETA_MAX / BETA_MIN, i / (POINTS - 1.0));
			double mach = Math.sqrt(1 + beta * beta);
			ratio[i] = ratio(mach, endPressureCoefficient(mach, angle, diameterRatio), angle, cylinderBaseCD);
		}
	}

	/** Ratio of the base pressure coefficient behind the boattail to that of a cylinder. */
	public double ratio(double mach) {
		double m = Math.max(mach, MIN_MACH);
		double t = Math.log(Math.sqrt(m * m - 1) / BETA_MIN) / Math.log(BETA_MAX / BETA_MIN) * (POINTS - 1);
		int i = (int) MathUtil.clamp(Math.floor(t), 0, POINTS - 2);
		double w = MathUtil.clamp(t - i, 0, 1);
		return ratio[i] + w * (ratio[i + 1] - ratio[i]);
	}

	/**
	 * @param mach  free-stream Mach number
	 * @param cp1   surface pressure coefficient at the end of the boattail
	 * @param angle boattail angle there (rad)
	 */
	static double ratio(double mach, double cp1, double angle, DoubleUnaryOperator cylinderBaseCD) {
		double maxAngle = Math.toRadians(MAX_ANGLE_DEG);
		double cylinder = cylinderBaseCD.applyAsDouble(mach);
		if (!(angle > 0) || !(cylinder > 0)) {
			return 1.0;
		}
		double q = 0.5 * GAMMA * mach * mach;
		// Local flow at the end of the boattail
		double p1 = MathUtil.clamp(1 + q * cp1, 0.05, 2.0);
		double m1 = Math.sqrt(Math.max(((1 + 0.2 * mach * mach) * Math.pow(p1, -2.0 / 7.0) - 1) * 5, MIN_MACH * MIN_MACH * 0.8));
		// Turn of the flow at a cylinder's base corner at that Mach number, less the boattail angle
		double turn = cornerAngle(m1, cylinderBaseCD) - Math.min(angle, maxAngle);
		double nu = Math.max(PrandtlMeyerExpansion.nu(m1) + turn, 1e-6);
		double mb = PrandtlMeyerExpansion.machFromNu(nu);
		double base = (1 - p1 * PrandtlMeyerExpansion.pressureRatio(m1, mb)) / q;
		double r = MathUtil.clamp(base / cylinder, 0.0, 1.0);
		double s = MathUtil.clamp((Math.toDegrees(angle) - MAX_ANGLE_DEG) / (SEPARATED_ANGLE_DEG - MAX_ANGLE_DEG), 0, 1);
		return r + (1 - r) * s * s * (3 - 2 * s);
	}

	/** Surface pressure coefficient at the aft end of a conical boattail. */
	static double endPressureCoefficient(double mach, double angle, double diameterRatio) {
		double deg = Math.min(Math.toDegrees(angle), MAX_ANGLE_DEG);
		double m = MathUtil.clamp(mach, CP_MACH[0], CP_MACH[CP_MACH.length - 1]);
		int i = cell(CP_MACH, m);
		int k = cell(CP_DIAMETER, diameterRatio);
		int last = CP_DIAMETER.length - 1;
		double wm = (m - CP_MACH[i]) / (CP_MACH[i + 1] - CP_MACH[i]);
		double cp = 0;
		for (int a = 0; a < 2; a++) {
			double[][] t = END_CP[i + a];
			double v;
			if (diameterRatio >= CP_DIAMETER[last]) {
				double w = Math.min((diameterRatio - CP_DIAMETER[last]) / (1 - CP_DIAMETER[last]), 1);
				v = (1 - w) * angleInterpolate(t, last, deg) + w * expansionCp(CP_MACH[i + a], Math.toRadians(deg));
			} else {
				double w = MathUtil.clamp((diameterRatio - CP_DIAMETER[k]) / (CP_DIAMETER[k + 1] - CP_DIAMETER[k]), 0, 1);
				v = (1 - w) * angleInterpolate(t, k, deg) + w * angleInterpolate(t, k + 1, deg);
			}
			cp += (a == 0 ? 1 - wm : wm) * v;
		}
		return cp;
	}

	private static double angleInterpolate(double[][] t, int k, double deg) {
		if (deg <= CP_ANGLE[0]) {
			return t[0][k] * Math.max(deg, 0) / CP_ANGLE[0];
		}
		int j = cell(CP_ANGLE, deg);
		double w = MathUtil.clamp((deg - CP_ANGLE[j]) / (CP_ANGLE[j + 1] - CP_ANGLE[j]), 0, 1);
		return (1 - w) * t[j][k] + w * t[j + 1][k];
	}

	/** Index i of the grid interval [x_i, x_i+1] holding v, the first or last one outside the grid. */
	private static int cell(double[] x, double v) {
		int i = 0;
		while (i < x.length - 2 && v >= x[i + 1]) {
			i++;
		}
		return i;
	}

	/** Pressure coefficient behind a two-dimensional Prandtl-Meyer turn, the vacuum value beyond the largest one. */
	static double expansionCp(double mach, double turn) {
		double nu = PrandtlMeyerExpansion.nu(mach) + turn;
		if (nu >= MAX_NU) {
			return AfterbodyWaveDrag.vacuumCp(mach);
		}
		double m2 = PrandtlMeyerExpansion.machFromNu(nu);
		return (PrandtlMeyerExpansion.pressureRatio(mach, m2) - 1) / (0.5 * GAMMA * mach * mach);
	}

	/** Prandtl-Meyer turn (rad) from Mach m to the base pressure of a cylinder in a stream of Mach m. */
	static double cornerAngle(double m, DoubleUnaryOperator cylinderBaseCD) {
		double pb = Math.max(1 - 0.5 * GAMMA * m * m * cylinderBaseCD.applyAsDouble(m), 1e-4);
		double mb = Math.sqrt(((1 + 0.2 * m * m) * Math.pow(pb, -2.0 / 7.0) - 1) * 5);
		return PrandtlMeyerExpansion.nu(mb) - PrandtlMeyerExpansion.nu(m);
	}
}
