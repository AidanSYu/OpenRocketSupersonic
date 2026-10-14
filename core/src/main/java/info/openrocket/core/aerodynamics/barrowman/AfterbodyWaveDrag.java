package info.openrocket.core.aerodynamics.barrowman;

import java.util.ArrayList;
import java.util.List;

import info.openrocket.core.rocketcomponent.SymmetricComponent;

/**
 * Zero-lift wave drag of a contracting afterbody (boattail) with attached flow, from linearized
 * supersonic flow over the body of revolution, and its development through the transonic range.
 * <p>
 * <b>Supersonic.</b> The body is represented by a line of supersonic sources of strength
 * U S'(x) / (2 pi) (von Karman and Moore 1932; the slender-body boundary condition), S(x) the
 * cross-sectional area of the body from its nose to the end of the afterbody. The axial
 * perturbation velocity at the surface r = R(x) is
 * <pre>
 *   u / U = -(1 / 2 pi) Integral_0^(x - beta R) S''(xi) dxi / sqrt((x - xi)^2 - beta^2 R^2)
 * </pre>
 * and the pressure coefficient is Cp = -2 u / U - R'^2. The drag of the afterbody is the
 * integral of Cp dS over it. S'' is taken piecewise constant between profile stations, with a
 * concentrated jump at every kink (a conical boattail's shoulder), so the integrals are done
 * exactly in terms of arccosh. This is the linear theory behind USAF DATCOM Section 4.2.3.1,
 * Method 1, Figs. 4.2.3.1-27 and -28 (Fraenkel, RAE Aero 2420, 1951), which it reproduces
 * (conical afterbodies within 5 % over 2l/(beta d) = 1-20; see AfterbodyWaveDragTest). It
 * includes the interference of the forebody on the afterbody when there is no cylinder
 * between them, as on the NACA RM-10. Ahead of a radius step (a shoulder or a base) the body
 * is taken as a semi-infinite cylinder, the setting of the DATCOM charts.
 * <p>
 * <b>Transonic.</b> Linear theory diverges as M approaches 1 (through ln beta whenever the
 * afterbody ends with a slope). DATCOM 4.2.3.1-B gives the transonic wave drag of parabolic
 * bodies from Rand RM-982 (Gilles) in Fig. 4.2.3.1-26 and the drag-divergence Mach number of
 * closed-nosed bodies in Fig. 4.2.3.1-25. Here the drag is the linear-theory value at M 1.2
 * (DATCOM's end of the transonic range) times the development of the parabolic bodies' wave
 * drag, C_Dw(M) / C_Dw(1.2), read from Fig. 4.2.3.1-26 at fineness ratios 7, 9 and 11 and
 * averaged (0.52, 0.74, 0.82 and 0.93 at M 1.0, 1.025, 1.05 and 1.1; the three agree within
 * 0.03). Below M 1 it rises from zero to the M 1 value. DATCOM's drag-divergence Mach number
 * (Fig. 4.2.3.1-25, 0.98 for fineness ratios above 8) is where the rise has reached a slope of
 * 0.1 per unit Mach, not where it starts, and DATCOM's own sample problem (p. 4.2.3.1-7) steps
 * the wave drag from zero to its M 1 value. Here the rise starts at the lower of that Mach
 * number and the one at which a cubic reaching the M 1 value with the chart's slope just above
 * M 1 is nowhere steeper than that slope (M 0.91); the rise is then C1 and never steeper than the
 * chart, which the trajectory integrator needs.
 */
public final class AfterbodyWaveDrag {

	/** Mach number above which linear theory is used (DATCOM's end of the transonic range). */
	public static final double LINEAR_THEORY_MACH = 1.2;

	/** Transonic development of DATCOM Fig. 4.2.3.1-26: Mach and C_Dw(M) / C_Dw(1.2). */
	private static final double[] TRANSONIC_MACH = { 1.0, 1.025, 1.05, 1.1, 1.2 };
	private static final double[] TRANSONIC_RATIO = { 0.52, 0.74, 0.82, 0.93, 1.0 };

	/** Drag-divergence Mach number of closed-nosed bodies, DATCOM Fig. 4.2.3.1-25. */
	private static final double[] MD_FINENESS = { 3, 4, 5, 6, 7, 8, 10 };
	private static final double[] MD_MACH = { 0.84, 0.90, 0.93, 0.95, 0.965, 0.975, 0.98 };

	/** Profile cells over the body length (at least {@link #MIN_CELLS_PER_COMPONENT} per component). */
	private static final int PROFILE_CELLS = 240;
	private static final int MIN_CELLS_PER_COMPONENT = 8;
	/** Quadrature segments over the afterbody. */
	private static final int AFTERBODY_SEGMENTS = 120;
	/** Tabulation of the supersonic drag: beta from that of M 1.2 to that of about M 8. */
	private static final int BETA_POINTS = 32;
	private static final double BETA_MAX = 8.0;

	private final double[] lnBeta = new double[BETA_POINTS];
	private final double[] dragArea = new double[BETA_POINTS];
	private final double bodyFineness;
	private final double divergenceMach;
	private final Profile profile;

	/**
	 * @param component the contracting transition; its profile and that of the symmetric
	 *                  components ahead of it (back to the nose or to the last radius step)
	 *                  define the source distribution
	 */
	public AfterbodyWaveDrag(SymmetricComponent component) {
		Profile p = Profile.build(component);
		this.profile = p;
		this.bodyFineness = p.bodyFineness;
		this.divergenceMach = interpolate(MD_FINENESS, MD_MACH, bodyFineness);
		double b0 = Math.log(Math.sqrt(LINEAR_THEORY_MACH * LINEAR_THEORY_MACH - 1));
		double b1 = Math.log(BETA_MAX);
		for (int i = 0; i < BETA_POINTS; i++) {
			lnBeta[i] = b0 + (b1 - b0) * i / (BETA_POINTS - 1);
			dragArea[i] = p.linearTheoryDragArea(Math.exp(lnBeta[i]));
		}
	}

	/**
	 * Wave drag of the afterbody as D/q (an area, m^2).
	 *
	 * @param mach freestream Mach number
	 * @return D/q, zero below the drag-divergence Mach number
	 */
	public double dragArea(double mach) {
		if (mach >= LINEAR_THEORY_MACH) {
			double lb = Math.log(Math.sqrt(mach * mach - 1));
			return interpolate(lnBeta, dragArea, lb);
		}
		return dragArea[0] * transonicFactor(mach, divergenceMach);
	}

	/**
	 * D/q of the afterbody by linear theory at the given beta = sqrt(M^2 - 1), without the
	 * transonic development.
	 */
	double linearTheoryDragArea(double beta) {
		return profile.linearTheoryDragArea(beta);
	}

	/** Fineness ratio (length / maximum diameter) of the profile used. */
	public double getBodyFineness() {
		return bodyFineness;
	}

	/** Drag-divergence Mach number used (DATCOM Fig. 4.2.3.1-25). */
	public double getDivergenceMach() {
		return divergenceMach;
	}

	/**
	 * C_Dw(M) / C_Dw(1.2): zero below the drag-divergence Mach number md, DATCOM Fig. 4.2.3.1-26
	 * from M 1 to 1.2 (monotone cubic through the read values), and a cubic rising from md with
	 * zero slope to the M = 1 value with the chart's slope there.
	 */
	static double transonicFactor(double mach, double md) {
		if (mach >= LINEAR_THEORY_MACH) {
			return 1.0;
		}
		if (mach < 1.0) {
			double s1 = (TRANSONIC_RATIO[1] - TRANSONIC_RATIO[0]) / (TRANSONIC_MACH[1] - TRANSONIC_MACH[0]);
			double h = 1.0 - Math.min(md, 1.0 - 1.5 * TRANSONIC_RATIO[0] / s1);
			double t = (mach - (1.0 - h)) / h;
			if (t <= 0) {
				return 0.0;
			}
			double t2 = t * t;
			double t3 = t2 * t;
			double y = (-2 * t3 + 3 * t2) * TRANSONIC_RATIO[0] + (t3 - t2) * h * s1;
			return Math.max(0.0, Math.min(y, TRANSONIC_RATIO[0]));
		}
		return monotoneCubic(TRANSONIC_MACH, TRANSONIC_RATIO, mach);
	}

	private static double interpolate(double[] x, double[] y, double v) {
		int n = x.length;
		if (v <= x[0]) {
			return y[0];
		}
		if (v >= x[n - 1]) {
			return y[n - 1];
		}
		int i = 0;
		while (v > x[i + 1]) {
			i++;
		}
		double w = (v - x[i]) / (x[i + 1] - x[i]);
		return y[i] + w * (y[i + 1] - y[i]);
	}

	/** Fritsch-Carlson monotone cubic through (x, y); zero slope at the last node. */
	private static double monotoneCubic(double[] x, double[] y, double v) {
		int n = x.length;
		double[] d = new double[n - 1];
		for (int i = 0; i < n - 1; i++) {
			d[i] = (y[i + 1] - y[i]) / (x[i + 1] - x[i]);
		}
		double[] m = new double[n];
		m[0] = d[0];
		m[n - 1] = 0.0;
		for (int i = 1; i < n - 1; i++) {
			if (d[i - 1] * d[i] <= 0) {
				m[i] = 0;
			} else {
				double w1 = 2 * (x[i + 1] - x[i]) + (x[i] - x[i - 1]);
				double w2 = (x[i + 1] - x[i]) + 2 * (x[i] - x[i - 1]);
				m[i] = (w1 + w2) / (w1 / d[i - 1] + w2 / d[i]);
			}
		}
		int i = 0;
		while (i < n - 2 && v > x[i + 1]) {
			i++;
		}
		double h = x[i + 1] - x[i];
		double t = (v - x[i]) / h;
		double t2 = t * t;
		double t3 = t2 * t;
		return (2 * t3 - 3 * t2 + 1) * y[i] + (t3 - 2 * t2 + t) * h * m[i]
				+ (-2 * t3 + 3 * t2) * y[i + 1] + (t3 - t2) * h * m[i + 1];
	}

	/** Sampled body profile from its start to the end of the afterbody. */
	static final class Profile {
		/** Station positions. */
		final double[] x;
		/** S' just aft (right) and just ahead (left) of each station. */
		final double[] spRight;
		final double[] spLeft;
		/** Afterbody extent and its profile functions. */
		final double x1;
		final double x2;
		final SymmetricComponent afterbody;
		final double bodyFineness;

		private Profile(double[] x, double[] spLeft, double[] spRight, double x1, double x2,
				SymmetricComponent afterbody, double bodyFineness) {
			this.x = x;
			this.spLeft = spLeft;
			this.spRight = spRight;
			this.x1 = x1;
			this.x2 = x2;
			this.afterbody = afterbody;
			this.bodyFineness = bodyFineness;
		}

		static Profile build(SymmetricComponent afterbody) {
			List<SymmetricComponent> chain = new ArrayList<>();
			chain.add(afterbody);
			SymmetricComponent prev = afterbody.getPreviousSymmetricComponent();
			SymmetricComponent cur = afterbody;
			for (int guard = 0; prev != null && guard < 256; guard++) {
				double rPrev = prev.getAftRadius();
				double rCur = cur.getForeRadius();
				if (Math.abs(rPrev - rCur) > 0.01 * Math.max(rCur, 1e-9) || prev.getLength() <= 0) {
					break;
				}
				chain.add(0, prev);
				cur = prev;
				prev = prev.getPreviousSymmetricComponent();
			}
			double total = 0;
			double maxR = 0;
			for (SymmetricComponent c : chain) {
				total += c.getLength();
				maxR = Math.max(maxR, Math.max(c.getForeRadius(), c.getAftRadius()));
			}
			// A body that does not start at a point is preceded by a semi-infinite cylinder,
			// represented here by one of five body lengths.
			SymmetricComponent first = chain.get(0);
			double lead = first.getForeRadius() > 1e-9 ? 5 * Math.max(total, 1e-6) : 0.0;
			List<Double> xs = new ArrayList<>();
			List<Double> left = new ArrayList<>();
			List<Double> right = new ArrayList<>();
			if (lead > 0) {
				xs.add(0.0);
				left.add(0.0);
				right.add(0.0);
			}
			double x0 = lead;
			for (SymmetricComponent c : chain) {
				double len = c.getLength();
				int n = Math.max(MIN_CELLS_PER_COMPONENT, (int) Math.ceil(PROFILE_CELLS * len / total));
				for (int k = 0; k <= n; k++) {
					double xl = len * k / n;
					double sl = k == 0 ? Double.NaN : areaSlope(c, xl, -1);
					double sr = k == n ? Double.NaN : areaSlope(c, xl, +1);
					double xa = x0 + xl;
					if (k == 0 && !xs.isEmpty() && Math.abs(xs.get(xs.size() - 1) - xa) < 1e-12) {
						right.set(right.size() - 1, sr);
					} else {
						xs.add(xa);
						left.add(Double.isNaN(sl) ? (left.isEmpty() ? 0.0 : right.get(right.size() - 1)) : sl);
						right.add(Double.isNaN(sr) ? 0.0 : sr);
					}
				}
				x0 += len;
			}
			// The leading cylinder: S' = 0 on both sides of the first station of the body
			if (lead > 0) {
				left.set(1, 0.0);
			} else {
				left.set(0, 0.0);
			}
			int n = xs.size();
			double[] xa = new double[n];
			double[] l = new double[n];
			double[] r = new double[n];
			for (int i = 0; i < n; i++) {
				xa[i] = xs.get(i);
				l[i] = left.get(i);
				r[i] = right.get(i);
			}
			double fineness = maxR > 0 ? total / (2 * maxR) : 0;
			return new Profile(xa, l, r, x0 - afterbody.getLength(), x0, afterbody, fineness);
		}

		/** dS/dx = 2 pi R R' of component c at local x, one-sided toward side (-1 left, +1 right). */
		private static double areaSlope(SymmetricComponent c, double xl, int side) {
			double len = c.getLength();
			double h = 1e-5 * Math.max(len, 1e-6);
			double xa = side < 0 ? Math.max(xl - h, 0) : xl;
			double xb = side < 0 ? xl : Math.min(xl + h, len);
			double ra = c.getRadius(xa);
			double rb = c.getRadius(xb);
			return Math.PI * (rb * rb - ra * ra) / (xb - xa);
		}

		double radius(double xAbs) {
			return afterbody.getRadius(Math.min(Math.max(xAbs - x1, 0), x2 - x1));
		}

		/** D/q of the afterbody by linear theory at the given beta. */
		double linearTheoryDragArea(double beta) {
			int n = x.length;
			double h = (x2 - x1) / AFTERBODY_SEGMENTS;
			double drag = 0;
			for (int q = 0; q < AFTERBODY_SEGMENTS; q++) {
				double xa = x1 + q * h;
				double xb = xa + h;
				double xm = 0.5 * (xa + xb);
				double rm = radius(xm);
				double ra = radius(xa);
				double rb = radius(xb);
				double rp = (rb - ra) / h;
				double sp = Math.PI * (rb * rb - ra * ra) / h;
				double br = beta * Math.max(rm, 1e-9);
				double u = 0;
				for (int j = 0; j < n - 1; j++) {
					double a = x[j];
					if (a >= xm - br) {
						break;
					}
					double b = Math.min(x[j + 1], xm - br);
					double cell = x[j + 1] - x[j];
					if (cell <= 0) {
						continue;
					}
					double c = (spLeft[j + 1] - spRight[j]) / cell;
					u += c * (acosh((xm - a) / br) - acosh((xm - b) / br));
				}
				u *= -1.0 / (2 * Math.PI);
				drag += (-2 * u - rp * rp) * sp * h;
				// Concentrated jumps of S' (kinks): -2 u contributes jump / (pi sqrt(...)), integrated
				// exactly over the segment.
				for (int k = 0; k < n; k++) {
					double jump = spRight[k] - spLeft[k];
					if (Math.abs(jump) < 1e-15 || x[k] >= xb - br) {
						continue;
					}
					double lo = Math.max(xa - x[k], br);
					double hi = xb - x[k];
					if (hi > lo) {
						drag += jump / Math.PI * (acosh(hi / br) - acosh(lo / br)) * sp;
					}
				}
			}
			return drag;
		}

		private static double acosh(double z) {
			return z > 1 ? Math.log(z + Math.sqrt(z * z - 1)) : 0.0;
		}
	}
}
