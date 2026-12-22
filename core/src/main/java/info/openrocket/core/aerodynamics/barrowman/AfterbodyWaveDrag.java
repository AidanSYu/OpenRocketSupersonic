package info.openrocket.core.aerodynamics.barrowman;

import java.util.ArrayList;
import java.util.List;

import info.openrocket.core.aerodynamics.AblationConfig;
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
 * integral of Cp dS over it. The profile is taken piecewise linear between stations, so S'' is
 * 2 pi R'^2 within a cell with a concentrated jump of S' at every station, and the integrals are
 * done exactly in terms of arccosh. This is the linear theory behind USAF DATCOM Section 4.2.3.1,
 * Method 1, Figs. 4.2.3.1-27 and -28 (Fraenkel, RAE Aero 2420, 1951), which it reproduces
 * (conical afterbodies within 5 % over 2l/(beta d) = 1-20; see AfterbodyWaveDragTest). It
 * includes the interference of the forebody on the afterbody when there is no cylinder
 * between them, as on the NACA RM-10. Ahead of a radius step (a shoulder or a base) the body
 * is taken as a semi-infinite cylinder, the setting of the DATCOM charts.
 * <p>
 * <b>Validity limits.</b> The theory is linear in the surface slope. Applied as it stands to the
 * near-vertical end of a power, ellipsoid, Haack or parabolic boattail of small shape parameter
 * (R ~ s^p at the end, so the integral of R'^2 dS diverges for p &lt; 1/2), or to a short steep
 * transition ahead of the afterbody, it gave afterbody drag coefficients of 10-60 on the annulus
 * area, of either sign depending on where the Mach wave from a steep kink landed (fuzz round 5).
 * Two physical limits now bound it:
 * <ul>
 * <li>The sources and the pressures are those of the dividing streamline: the smallest profile
 *     over the body whose slope nowhere exceeds 1/2, the boattail of length equal to its
 *     diameter change that the upstream boattail charge (and the weight in
 *     SymmetricComponentCalc) takes as fully separated. Behind a steeper aft-facing surface the
 *     streamline leaves the corner at that slope and ahead of a steeper forward-facing one it
 *     rises at that slope, enclosing the dead-air regions. The pressure on the actual afterbody
 *     surface is that of the streamline at the same station (no pressure difference across the
 *     thin separated layer), so the drag is the integral of that pressure over the actual area
 *     change. A profile no steeper than 1/2 is its own dividing streamline and is unchanged.</li>
 * <li>The mean pressure coefficient on each cell of the afterbody is bounded below by the vacuum
 *     value -2 / (gamma M^2) and above by the stagnation value behind a normal shock (Rayleigh
 *     pitot formula, NACA Report 1135 Eq. 100). The vacuum line is the asymptote of the
 *     second-order theory and data for steep conical boattails in DATCOM Fig. 4.2.3.1-65.</li>
 * </ul>
 * Since the afterbody contracts monotonically, its drag is then at most the vacuum value
 * 2 / (gamma M^2), and at least minus the stagnation value, on the annulus area.
 * <p>
 * <b>Near field.</b> Sources on the axis act on the surface only a distance beta R downstream, so linear
 * theory misses most of the drag of a boattail shorter than that: for diameter ratios above 0.8 it returns
 * 5-35 % of the two-dimensional Prandtl-Meyer value such a boattail must approach; on long steep ones it is up
 * to 50 % high. The drag is therefore the Euler solution of {@link BoattailWaveDragTable} for the mean slope,
 * diameter ratio and fullness of the profile, plus the difference linear theory gives between the actual body
 * ahead of the afterbody and the ogive-cylinder of the table: the interference of the forebody
 * ({@link AblationConfig#eulerBoattailDrag}).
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

	/**
	 * Steepest surface slope |dR/dx| the attached flow follows: a boattail whose length equals its
	 * diameter change (fineness 1), which the upstream boattail charge takes as fully separated.
	 */
	static final double MAX_ATTACHED_SLOPE = 0.5;

	/**
	 * Largest change of the afterbody drag by the body ahead of it that linear theory is trusted with. Just
	 * behind a steep nose shoulder it overstates the interference and can reverse the sign of the drag.
	 */
	private static final double MAX_INTERFERENCE = 0.5;

	private static final double GAMMA = 1.4;

	/** Transonic development of DATCOM Fig. 4.2.3.1-26: Mach and C_Dw(M) / C_Dw(1.2). */
	private static final double[] TRANSONIC_MACH = { 1.0, 1.025, 1.05, 1.1, 1.2 };
	private static final double[] TRANSONIC_RATIO = { 0.52, 0.74, 0.82, 0.93, 1.0 };

	/** Drag-divergence Mach number of closed-nosed bodies, DATCOM Fig. 4.2.3.1-25. */
	private static final double[] MD_FINENESS = { 3, 4, 5, 6, 7, 8, 10 };
	private static final double[] MD_MACH = { 0.84, 0.90, 0.93, 0.95, 0.965, 0.975, 0.98 };

	/** Profile cells over the body ahead of the afterbody (at least {@link #MIN_CELLS_PER_COMPONENT} per component). */
	private static final int PROFILE_CELLS = 240;
	private static final int MIN_CELLS_PER_COMPONENT = 8;
	/** Profile cells over the ogive of the reference forebody. */
	private static final int REFERENCE_NOSE_CELLS = 60;
	/** Profile cells (and quadrature segments) over the afterbody. */
	private static final int AFTERBODY_SEGMENTS = 120;
	/** Tabulation of the supersonic drag: beta from that of M 1.2 to that of about M 10. */
	private static final int BETA_POINTS = 36;
	private static final double BETA_MAX = 10.0;

	private final double[] lnBeta = new double[BETA_POINTS];
	private final double[] dragArea = new double[BETA_POINTS];
	private final double bodyFineness;
	private final double divergenceMach;
	private final double annulus;
	private final Profile profile;
	/** The afterbody behind the nose and cylinder of the Euler table; null without a contraction. */
	private final Profile reference;
	private final double diameterRatio;
	private final double meanSlope;
	/** Initial slope over mean slope of the profile, of the table's family: 1 a cone, 0 a tangent parabola. */
	private final double curve;
	/** Weight of the table: below its shallowest mean angle linear theory takes over. */
	private final double tableWeight;
	private final boolean eulerCorrected = AblationConfig.eulerBoattailDrag;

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
		this.annulus = Math.PI * (p.body[p.i1] * p.body[p.i1] - p.body[p.i2] * p.body[p.i2]);
		double r1 = p.body[p.i1];
		double r2 = p.body[p.i2];
		double length = p.x[p.i2] - p.x[p.i1];
		boolean contracts = r2 < r1 * (1 - 1e-6) && length > 0;
		this.reference = contracts && eulerCorrected ? p.behindReferenceForebody() : null;
		this.diameterRatio = contracts ? r2 / r1 : 1;
		this.meanSlope = contracts ? Math.min((r1 - r2) / length, MAX_ATTACHED_SLOPE) : 0;
		this.curve = contracts ? p.afterbodyCurve() : 1;
		this.tableWeight = contracts ? Math.min(meanSlope / Math.tan(Math.toRadians(2.5)), 1.0) : 0;
		double b0 = Math.log(Math.sqrt(LINEAR_THEORY_MACH * LINEAR_THEORY_MACH - 1));
		double b1 = Math.log(BETA_MAX);
		for (int i = 0; i < BETA_POINTS; i++) {
			lnBeta[i] = b0 + (b1 - b0) * i / (BETA_POINTS - 1);
			dragArea[i] = boundedDragArea(Math.exp(lnBeta[i]));
		}
	}

	/**
	 * Wave drag of the afterbody as D/q (an area, m^2).
	 *
	 * @param mach freestream Mach number
	 * @return D/q, zero below the drag-divergence Mach number
	 */
	public double dragArea(double mach) {
		double m = Math.max(mach, LINEAR_THEORY_MACH);
		double d;
		if (mach >= LINEAR_THEORY_MACH) {
			d = interpolate(lnBeta, dragArea, Math.log(Math.sqrt(mach * mach - 1)));
		} else {
			d = dragArea[0] * transonicFactor(mach, divergenceMach);
		}
		// The tabulated values are within the bounds; their interpolation between the nodes, and
		// the last node's value beyond M 10, need not be.
		return Math.min(Math.max(d, -stagnationCp(m) * annulus), -vacuumCp(m) * annulus);
	}

	/**
	 * D/q of the afterbody by linear theory at the given beta = sqrt(M^2 - 1), without the
	 * transonic development and without the pressure bounds (on the dividing streamline, which is
	 * the body itself where its slope is at most 1/2).
	 */
	double linearTheoryDragArea(double beta) {
		return profile.dragArea(beta, false);
	}

	/** D/q at the given beta with the vacuum and stagnation pressure bounds and the near-field correction. */
	double boundedDragArea(double beta) {
		double d = profile.dragArea(beta, true);
		if (eulerCorrected && reference != null) {
			double mach = Math.sqrt(1 + beta * beta);
			double euler = BoattailWaveDragTable.annulusDragCoefficient(mach, meanSlope, diameterRatio, curve) * annulus;
			double interference = d - reference.dragArea(beta, true);
			double bound = MAX_INTERFERENCE * euler;
			d += tableWeight * (euler + Math.min(Math.max(interference, -bound), bound) - d);
			d = Math.min(Math.max(d, -stagnationCp(mach) * annulus), -vacuumCp(mach) * annulus);
		}
		return d;
	}

	/** Whether the tabulated drag includes the near-field correction. */
	boolean isEulerCorrected() {
		return eulerCorrected;
	}

	/** Fineness ratio (length / maximum diameter) of the profile used. */
	public double getBodyFineness() {
		return bodyFineness;
	}

	/** Drag-divergence Mach number used (DATCOM Fig. 4.2.3.1-25). */
	public double getDivergenceMach() {
		return divergenceMach;
	}

	/** Vacuum pressure coefficient -2 / (gamma M^2). */
	static double vacuumCp(double mach) {
		return -2 / (GAMMA * mach * mach);
	}

	/**
	 * Stagnation pressure coefficient behind a normal shock, (p02 / p - 1) / (gamma M^2 / 2),
	 * from the Rayleigh pitot formula (NACA Report 1135, Eq. 100); M at least 1.
	 */
	static double stagnationCp(double mach) {
		double m2 = mach * mach;
		double g = GAMMA;
		double pitot = Math.pow((g + 1) * (g + 1) * m2 / (4 * g * m2 - 2 * (g - 1)), g / (g - 1))
				* (1 - g + 2 * g * m2) / (g + 1);
		return (pitot - 1) / (0.5 * g * m2);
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

	/**
	 * Piecewise-linear body profile from its start to the end of the afterbody, and the dividing
	 * streamline over it ({@link #envelope}).
	 */
	static final class Profile {
		/** Station positions, body radii and radii of the dividing streamline. */
		final double[] x;
		final double[] body;
		final double[] r;
		/** Index of the first and last station of the afterbody. */
		final int i1;
		final int i2;
		final double bodyFineness;

		/*
		 * Of the profile r, independent of beta: the slope of each cell, its S'' = 2 pi R'^2, and
		 * the jump of S' = 2 pi R R' at each station; and whether x is finite and non-decreasing.
		 */
		private final double[] slope;
		private final double[] curvature;
		private final double[] jump;
		private final boolean ordered;

		private Profile(double[] x, double[] body, double[] r, int i1, int i2, double bodyFineness) {
			this.x = x;
			this.body = body;
			this.r = r;
			this.i1 = i1;
			this.i2 = i2;
			this.bodyFineness = bodyFineness;
			int n = x.length;
			slope = new double[Math.max(n - 1, 0)];
			curvature = new double[Math.max(n - 1, 0)];
			for (int j = 0; j < n - 1; j++) {
				slope[j] = (r[j + 1] - r[j]) / (x[j + 1] - x[j]);
				curvature[j] = 2 * Math.PI * slope[j] * slope[j];
			}
			jump = new double[n];
			for (int k = 1; k < n - 1; k++) {
				jump[k] = 2 * Math.PI * r[k] * (slope[k] - slope[k - 1]);
			}
			boolean o = true;
			for (int i = 0; i < n; i++) {
				if (!Double.isFinite(x[i]) || (i > 0 && !(x[i - 1] <= x[i]))) {
					o = false;
					break;
				}
			}
			ordered = o;
		}

		/** This afterbody behind the tangent ogive and cylinder of {@link BoattailWaveDragTable}. */
		Profile behindReferenceForebody() {
			int aft = i2 - i1;
			double foreRadius = body[i1];
			double[] xs = new double[REFERENCE_NOSE_CELLS + 1 + aft + 1];
			double[] rs = new double[xs.length];
			double nose = BoattailWaveDragTable.REFERENCE_NOSE_LENGTH;
			double rho = (nose * nose + 1) / 2;
			for (int k = 0; k <= REFERENCE_NOSE_CELLS; k++) {
				double t = nose * k / REFERENCE_NOSE_CELLS;
				xs[k] = foreRadius * t;
				rs[k] = foreRadius * (Math.sqrt(rho * rho - (nose - t) * (nose - t)) + 1 - rho);
			}
			rs[0] = 0;
			int start = REFERENCE_NOSE_CELLS + 1;
			double x0 = foreRadius * (nose + BoattailWaveDragTable.REFERENCE_CYLINDER_LENGTH);
			for (int k = 0; k <= aft; k++) {
				xs[start + k] = x0 + x[i1 + k] - x[i1];
				rs[start + k] = body[i1 + k];
			}
			return new Profile(xs, rs, envelope(xs, rs, true), start, start + aft, 0);
		}

		/**
		 * The member of the table's family with the same mean radius over the afterbody: the mean of
		 * a s + (1 - a) s^2 is 1/3 + a/6. Profiles fuller than the parabola or hollower than the cone take those.
		 */
		double afterbodyCurve() {
			double sum = 0;
			for (int k = i1; k < i2; k++) {
				sum += (body[i1] - 0.5 * (body[k] + body[k + 1])) * (x[k + 1] - x[k]);
			}
			double mean = sum / ((body[i1] - body[i2]) * (x[i2] - x[i1]));
			return Math.min(Math.max(6 * (mean - 1.0 / 3), 0), 1);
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
			double ahead = 0;
			double maxR = 0;
			for (SymmetricComponent c : chain) {
				total += c.getLength();
				if (c != afterbody) {
					ahead += c.getLength();
				}
				maxR = Math.max(maxR, Math.max(c.getForeRadius(), c.getAftRadius()));
			}
			// A body that does not start at a point is preceded by a semi-infinite cylinder,
			// represented here by one of five body lengths.
			SymmetricComponent first = chain.get(0);
			double lead = first.getForeRadius() > 1e-9 ? 5 * Math.max(total, 1e-6) : 0.0;
			List<Double> xs = new ArrayList<>();
			List<Double> rs = new ArrayList<>();
			if (lead > 0) {
				xs.add(0.0);
				rs.add(first.getForeRadius());
			}
			double x0 = lead;
			int i1 = 0;
			for (SymmetricComponent c : chain) {
				double len = c.getLength();
				int n = c == afterbody ? AFTERBODY_SEGMENTS
						: Math.max(MIN_CELLS_PER_COMPONENT, (int) Math.ceil(PROFILE_CELLS * len / Math.max(ahead, 1e-12)));
				for (int k = 0; k <= n; k++) {
					double xl = k == n ? len : len * k / n;
					double xa = x0 + xl;
					if (k == 0 && !xs.isEmpty() && Math.abs(xs.get(xs.size() - 1) - xa) < 1e-12) {
						if (c == afterbody) {
							i1 = xs.size() - 1;
						}
						continue;
					}
					if (k == 0 && c == afterbody) {
						i1 = xs.size();
					}
					xs.add(xa);
					rs.add(Math.max(c.getRadius(Math.min(xl, len)), 0.0));
				}
				x0 += len;
			}
			int n = xs.size();
			double[] xa = new double[n];
			double[] ract = new double[n];
			for (int i = 0; i < n; i++) {
				xa[i] = xs.get(i);
				ract[i] = rs.get(i);
			}
			double fineness = maxR > 0 ? total / (2 * maxR) : 0;
			return new Profile(xa, ract, envelope(xa, ract, lead == 0), i1, n - 1, fineness);
		}

		/**
		 * The smallest profile above the body whose slope nowhere exceeds
		 * {@link #MAX_ATTACHED_SLOPE}, max over y of (R(y) - slope |x - y|), by a forward and a
		 * backward pass; from a pointed nose it is in addition kept within the cone of that slope
		 * from the tip.
		 */
		static double[] envelope(double[] x, double[] radius, boolean pointed) {
			int n = x.length;
			double[] e = radius.clone();
			for (int i = 1; i < n; i++) {
				e[i] = Math.max(e[i], e[i - 1] - MAX_ATTACHED_SLOPE * (x[i] - x[i - 1]));
			}
			for (int i = n - 2; i >= 0; i--) {
				e[i] = Math.max(e[i], e[i + 1] - MAX_ATTACHED_SLOPE * (x[i + 1] - x[i]));
			}
			if (pointed) {
				for (int i = 0; i < n; i++) {
					e[i] = Math.min(e[i], radius[0] + MAX_ATTACHED_SLOPE * (x[i] - x[0]));
				}
			}
			return e;
		}

		/**
		 * D/q of the afterbody at the given beta, with the mean pressure coefficient of every cell
		 * bounded by the vacuum and stagnation values when {@code bounded}.
		 */
		double dragArea(double beta, boolean bounded) {
			int n = x.length;
			double mach = Math.sqrt(1 + beta * beta);
			double cpMin = vacuumCp(mach);
			double cpMax = stagnationCp(mach);
			double drag = 0;
			for (int q = i1; q < i2; q++) {
				double xa = x[q];
				double xb = x[q + 1];
				double h = xb - xa;
				double xm = 0.5 * (xa + xb);
				double rm = 0.5 * (r[q] + r[q + 1]);
				double rp = slope[q];
				double dS = Math.PI * (body[q + 1] * body[q + 1] - body[q] * body[q]);
				double br = beta * Math.max(rm, 1e-9);
				// -2 u at the cell midpoint from S'' = 2 pi R'^2 within the cells upstream
				// A cell is reached only when the previous one ended at its station
				// (x[j] < xm - br), so the previous cell's upper term is its lower term.
				double u = 0;
				double upper = 0;
				for (int j = 0; j < n - 1; j++) {
					double a = x[j];
					if (a >= xm - br) {
						break;
					}
					double b = Math.min(x[j + 1], xm - br);
					double lower = j == 0 ? acosh((xm - a) / br) : upper;
					upper = acosh((xm - b) / br);
					u += curvature[j] * (lower - upper);
				}
				double cpIntegral = (u / Math.PI) * h;
				// Concentrated jumps of S': -2 u = jump / (pi sqrt(...)), integrated exactly over the cell
				for (int k = 1; k < n - 1; k++) {
					if (x[k] >= xb - br) {
						if (ordered) {
							// so is every station after it
							break;
						}
						continue;
					}
					if (jump[k] == 0) {
						continue;
					}
					double lo = Math.max(xa - x[k], br);
					double hi = xb - x[k];
					if (hi > lo) {
						cpIntegral += jump[k] / Math.PI * (acosh(hi / br) - acosh(lo / br));
					}
				}
				double cp = cpIntegral / h - rp * rp;
				if (bounded) {
					cp = Math.min(Math.max(cp, cpMin), cpMax);
				}
				drag += cp * dS;
			}
			return drag;
		}

		private static double acosh(double z) {
			return z > 1 ? Math.log(z + Math.sqrt(z * z - 1)) : 0.0;
		}
	}
}
