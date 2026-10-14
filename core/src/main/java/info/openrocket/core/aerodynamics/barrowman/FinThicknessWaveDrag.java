package info.openrocket.core.aerodynamics.barrowman;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import info.openrocket.core.aerodynamics.AblationConfig;
import info.openrocket.core.aerodynamics.shocks.ObliqueShockSolver;

/**
 * Zero-lift thickness wave drag of a fin panel at supersonic speed by linear theory, for the
 * actual planform (sweep, taper, tip) and section, with the edge-sonic kinks of linear theory
 * replaced by their average over the Mach band in which the linearisation fails.
 * <p>
 * <b>Linear theory.</b> The fin and its mirror image in the body surface form a thin wing whose
 * thickness is a planar source sheet of strength U dt/dx. Its wave drag is given exactly, within
 * linear theory, by Hayes' supersonic area rule (W.D. Hayes, "Linearized Supersonic Flow", NAA
 * Report AL-222, 1947; R.T. Jones, NACA Report 1284, 1956; NASA TN D-1340): the average over the
 * roll angle theta of the von Karman slender-body drag of the equivalent bodies whose area
 * distributions are those cut by the oblique Mach planes x - beta (y cos theta + z sin theta) =
 * x0,
 * <pre>
 *   D / q = (1 / 2 pi) Integral_0^2pi dtheta [ -(1 / 2 pi) Integral Integral S''(x1) S''(x2) ln|x1 - x2| ],
 *   S(x0, theta) = Integral t(x0 + beta y cos theta, y) dy.
 * </pre>
 * For a planar wing S depends on theta only through k = beta cos theta, so with D(k) the equivalent-body
 * drag of the cut family x = x0 + k y, D / q = (2 / pi) Integral_0^beta D(k) dk / sqrt(beta^2 - k^2).
 * D(k) is a property of the geometry alone: it is computed once on a k grid (clustered about the
 * edge slopes |dx/dy|, where it is singular) and the Mach dependence follows by quadrature, exact
 * for D piecewise linear in k. The thickness slope dt/dx is constant over each region of the
 * planform bounded by straight edges, ridge lines and span stations, so S'(x0) is piecewise linear
 * in x0 with breaks where a cut passes a region corner, and the von Karman double integral is
 * evaluated in closed form, (1 / 2 pi) Sum_p Sum_q dS'''_p dS'''_q g(x_p - x_q) with
 * g(u) = u^2 ln|u| / 2 - 3 u^2 / 4 and dS'''_p the jumps of S'' at the breaks.
 * <p>
 * This reproduces the linear-theory charts of Bishop and Cane, "Charts of the Theoretical Wave
 * Drag of Wings at Zero Lift", ARC C.P. 313 (1956), compiled from Puckett, Margolis, Multhopp and
 * Winter, Nielsen and others: the two-dimensional value 4 tau^2 / beta of rectangular wings, the
 * infinite swept wing above the tip interaction, and the tapered and delta charts (see
 * FinThicknessWaveDragTest). The simple-sweep estimate it replaces, K tau^2 cot(Lambda_LE) for a
 * subsonic leading edge, ignored the ridge lines and the trailing edge and charged an infinite
 * swept wing (which in linear theory has no wave drag behind a subsonic edge) a constant drag.
 * <p>
 * <b>Edge-sonic bands.</b> Linear theory has a kink, and a finite-wing peak, whenever an edge or
 * ridge line becomes sonic (C.P. 313, Section 2.2: "these kinks are not realised in practice since
 * they correspond to flow conditions for which the linearised equation is no longer valid"). In
 * the plane normal to an edge the flow is transonic, and linear theory fails, where
 * |M_n^2 - 1| &lt; ((gamma + 1) theta_n)^(2/3) (the transonic similarity parameter of order one;
 * Spreiter, NACA Report 1153; Hoerner, Fluid-Dynamic Drag, Ch. 16), M_n = M cos(Lambda) and
 * theta_n the turning of the surface across the edge in the normal plane. The drag in such a band
 * is the average of the linear-theory drag over the band: a moving average in beta whose
 * half-width is half the band at the sonic condition and fades to zero (C1) two half-widths away.
 * Against the NACA RM L55D13 delta wings (Henderson 1955; 7 planforms and ridge positions, M 1.62,
 * 1.93 and 2.41) this gives the measured wave drag within 10 % on average, where the unsmoothed
 * theory is 20 % off and the former simple-sweep estimate 23 %. A leading edge's band extends to the
 * Mach number at which its normal-plane wedge carries an attached shock
 * ({@link AblationConfig#finWaveDragAttachmentBand}, {@link #averagingHalfWidth}); with it E.S. Love's
 * thick delta wings (NACA Report 1238), on which the transonic band alone was 25-34 % high near the
 * sonic edge, are within 6 % on average, and the RM L55D13 wings stay within 6 %.
 * <p>
 * The drag is split into the shares of the leading- and trailing-edge regions (each region's own
 * drag plus half of the interaction), so that a caller can bound each part by its nonlinear limit.
 */
public final class FinThicknessWaveDrag {

	/** Ratio of specific heats. */
	private static final double GAMMA = 1.4;
	/** Tabulation of the drag over beta: step and end (beyond it the drag falls as 1 / beta). */
	private static final double BETA_STEP = 0.02;
	private static final double BETA_TABLE_MAX = 8.0;
	/** k grid: uniform base, and geometric clusters about each edge slope. */
	private static final int K_BASE_POINTS = 80;
	private static final double K_MIN = 1e-6;
	private static final double K_CLUSTER_EPS = 1e-6;
	private static final double K_CLUSTER_RATIO = 1.25;
	private static final double K_CLUSTER_SPAN = 1.0;
	/** Edge slopes closer than this are clustered together. */
	private static final double SLOPE_MERGE = 1e-3;
	private static final int MAX_CLUSTERED_SLOPES = 12;

	private static final int CACHE_SIZE = 256;
	private static final Map<String, FinThicknessWaveDrag> CACHE = new LinkedHashMap<>(64, 0.75f, true) {
		@Override
		protected boolean removeEldestEntry(Map.Entry<String, FinThicknessWaveDrag> eldest) {
			return size() > CACHE_SIZE;
		}
	};

	/** One planform region of constant thickness slope, between two straight lines in a strip. */
	private static final class Region {
		final double y0, y1, lo0, lo1, hi0, hi1, slope;
		final boolean trailing;
		/** True when the region's forward line is the fin's leading edge. */
		final boolean atLeadingEdge;

		Region(double y0, double y1, double lo0, double lo1, double hi0, double hi1, double slope,
				boolean trailing, boolean atLeadingEdge) {
			this.atLeadingEdge = atLeadingEdge;
			this.y0 = y0;
			this.y1 = y1;
			this.lo0 = lo0;
			this.lo1 = lo1;
			this.hi0 = hi0;
			this.hi1 = hi1;
			this.slope = slope;
			this.trailing = trailing;
		}

		/** Length in y of the cut x = x0 + k y inside the region. */
		double cutLength(double x0, double k) {
			double dy = y1 - y0;
			double uLo = 0.0;
			double uHi = dy;
			double la = (lo1 - lo0) / dy;
			double hb = (hi1 - hi0) / dy;
			// x0 + k y >= lo(y): (k - la) u >= lo0 - x0 - k y0
			double c1 = k - la;
			double r1 = lo0 - x0 - k * y0;
			if (Math.abs(c1) < 1e-14) {
				if (r1 > 0) {
					return 0.0;
				}
			} else if (c1 > 0) {
				uLo = Math.max(uLo, r1 / c1);
			} else {
				uHi = Math.min(uHi, r1 / c1);
			}
			// x0 + k y <= hi(y): (hb - k) u >= x0 + k y0 - hi0
			double c2 = hb - k;
			double r2 = x0 + k * y0 - hi0;
			if (Math.abs(c2) < 1e-14) {
				if (r2 > 0) {
					return 0.0;
				}
			} else if (c2 > 0) {
				uLo = Math.max(uLo, r2 / c2);
			} else {
				uHi = Math.min(uHi, r2 / c2);
			}
			return Math.max(0.0, uHi - uLo);
		}
	}

	/** Planform (normalised by the reference length): span stations, leading and trailing edges. */
	private final double panelArea;
	private final List<Region> regions;
	private final double[] vertexX;
	private final double[] vertexY;
	/** Edge slopes |dx/dy| and the total-thickness slope jump across each edge. */
	private final double[] edgeSlope;
	private final double[] edgeTurn;
	/**
	 * Each edge's nonlinear band in beta, [bandLo, bandHi] ({@link #averagingHalfWidth}); bandHi is
	 * infinite for a leading edge whose shock never attaches.
	 */
	private final double[] bandLo;
	private final double[] bandHi;
	/** {@link AblationConfig#finWaveDragAttachmentBand} at construction. */
	private final boolean attachmentBand;
	/** Section correction (exact section factor over that of its polygon). */
	private final double sectionCorrection;

	/** D/q of the leading share, trailing share on the beta grid, and their running integrals. */
	private final double[] wLead;
	private final double[] wTrail;
	private final double[] cLead;
	private final double[] cTrail;
	/**
	 * Running maximum, from beta = 0 up to each grid point, of the lift the edge-sonic averaging gives
	 * the leading share over linear theory (see {@link #leadingAveragingLiftPlanformCD}).
	 */
	private final double[] liftLead;

	private FinThicknessWaveDrag(List<Region> regions, double panelArea, double sectionCorrection,
			boolean attachmentBand) {
		this.regions = regions;
		this.attachmentBand = attachmentBand;
		this.panelArea = panelArea;
		this.sectionCorrection = sectionCorrection;

		List<double[]> vertices = new ArrayList<>();
		for (Region r : regions) {
			vertices.add(new double[] { r.lo0, r.y0 });
			vertices.add(new double[] { r.lo1, r.y1 });
			vertices.add(new double[] { r.hi0, r.y0 });
			vertices.add(new double[] { r.hi1, r.y1 });
		}
		vertices.sort((a, b) -> a[0] != b[0] ? Double.compare(a[0], b[0]) : Double.compare(a[1], b[1]));
		List<double[]> unique = new ArrayList<>();
		for (double[] v : vertices) {
			if (unique.isEmpty() || Math.abs(unique.get(unique.size() - 1)[0] - v[0]) > 1e-12
					|| Math.abs(unique.get(unique.size() - 1)[1] - v[1]) > 1e-12) {
				unique.add(v);
			}
		}
		vertexX = new double[unique.size()];
		vertexY = new double[unique.size()];
		for (int i = 0; i < unique.size(); i++) {
			vertexX[i] = unique.get(i)[0];
			vertexY[i] = unique.get(i)[1];
		}

		// Edges: every region boundary line, with the thickness-slope jump across it. A line shared by
		// two regions (a ridge where two wedges meet) carries the sum.
		List<double[]> edges = new ArrayList<>();
		for (Region r : regions) {
			double dy = r.y1 - r.y0;
			// The slope jumps by +slope entering the region and by -slope leaving it
			addEdge(edges, r.lo0, r.lo1, r.y0, Math.abs(r.lo1 - r.lo0) / dy, r.slope, r.atLeadingEdge);
			addEdge(edges, r.hi0, r.hi1, r.y0, Math.abs(r.hi1 - r.hi0) / dy, -r.slope, false);
		}
		// One entry per distinct slope, with the largest turning (the edges of a strip repeat in the next)
		edges.sort((a, b) -> Double.compare(a[3], b[3]));
		List<double[]> merged = new ArrayList<>();
		for (double[] e : edges) {
			double turn = Math.abs(e[4]);
			if (turn < 1e-12) {
				continue;
			}
			double leTurn = e[5] > 0 ? turn : 0.0;
			double[] last = merged.isEmpty() ? null : merged.get(merged.size() - 1);
			if (last != null && Math.abs(last[0] - e[3]) <= SLOPE_MERGE * Math.max(1.0, e[3])) {
				last[1] = Math.max(last[1], turn);
				last[2] = Math.max(last[2], leTurn);
			} else {
				merged.add(new double[] { e[3], turn, leTurn });
			}
		}
		edgeSlope = new double[merged.size()];
		edgeTurn = new double[merged.size()];
		bandLo = new double[merged.size()];
		bandHi = new double[merged.size()];
		for (int i = 0; i < merged.size(); i++) {
			double s = merged.get(i)[0];
			edgeSlope[i] = s;
			edgeTurn[i] = merged.get(i)[1];
			// Transonic band |M_n^2 - 1| < ((gamma + 1) theta_n)^(2/3), in beta (M_n = M cos(Lambda),
			// 1 / cos^2(Lambda) = 1 + s^2)
			double cos = 1.0 / Math.sqrt(1 + s * s);
			double thetaN = 0.5 * edgeTurn[i] / cos;
			double band = Math.pow((GAMMA + 1) * thetaN, 2.0 / 3.0) * (1 + s * s);
			bandLo[i] = Math.sqrt(Math.max(0.0, s * s - band));
			bandHi[i] = Math.sqrt(s * s + band);
			double leadingTurn = merged.get(i)[2];
			if (attachmentBand && leadingTurn > 0) {
				// A leading edge stays nonlinear until its normal-plane wedge can carry an attached shock
				double attach = attachmentMach(Math.atan(0.5 * leadingTurn / cos));
				bandHi[i] = Double.isInfinite(attach) ? attach
						: Math.max(bandHi[i], Math.sqrt(Math.max(0.0, attach * attach * (1 + s * s) - 1)));
			}
		}

		// D(k) on the clustered grid
		double[] k = kGrid();
		double[] dLL = new double[k.length];
		double[] dTT = new double[k.length];
		double[] dLT = new double[k.length];
		double[] tmp = new double[3];
		for (int i = 0; i < k.length; i++) {
			kernels(k[i], tmp);
			dLL[i] = tmp[0];
			dTT[i] = tmp[1];
			dLT[i] = tmp[2];
		}

		// Shares: leading = D_LL + D_LT, trailing = D_TT + D_LT; tabulated over beta
		int n = (int) Math.round(BETA_TABLE_MAX / BETA_STEP) + 1;
		wLead = new double[n];
		wTrail = new double[n];
		double[] lead = new double[k.length];
		double[] trail = new double[k.length];
		for (int i = 0; i < k.length; i++) {
			lead[i] = dLL[i] + dLT[i];
			trail[i] = dTT[i] + dLT[i];
		}
		double[] average = new double[2];
		for (int j = 0; j < n; j++) {
			double beta = j * BETA_STEP;
			machAverage(k, lead, trail, beta, average);
			wLead[j] = sectionCorrection * average[0];
			wTrail[j] = sectionCorrection * average[1];
		}
		cLead = cumulative(wLead);
		cTrail = cumulative(wTrail);

		liftLead = new double[n];
		double run = 0;
		for (int j = 0; j < n; j++) {
			double beta = j * BETA_STEP;
			run = Math.max(run, share(wLead, cLead, beta) - linear(wLead, beta));
			liftLead[j] = run;
		}
	}

	private static void addEdge(List<double[]> edges, double x0, double x1, double y0, double slope, double turn,
			boolean leadingEdge) {
		for (double[] e : edges) {
			if (Math.abs(e[0] - x0) < 1e-12 && Math.abs(e[1] - x1) < 1e-12 && Math.abs(e[2] - y0) < 1e-12) {
				e[4] += turn;
				return;
			}
		}
		edges.add(new double[] { x0, x1, y0, slope, turn, leadingEdge ? 1 : 0 });
	}

	// ==================== Construction ====================

	/**
	 * Fin of plate thickness T with wedge (bevel) edges of absolute length: the leading-edge wedge
	 * x1 and the trailing-edge wedge x3 (0 for none: a blunt trailing edge, whose base is not wave
	 * drag). Where the chord is shorter than x1 + x3 the wedges meet in a ridge (the thickness there
	 * is below T); the slopes T / x1 and -T / x3 are those of the plate's bevels everywhere.
	 *
	 * @param y         span stations from the root, ascending (m)
	 * @param xLead     leading edge at each station (m)
	 * @param xTrail    trailing edge at each station (m)
	 * @param thickness plate thickness T (m)
	 * @param x1        leading-edge wedge length (m), &gt; 0
	 * @param x3        trailing-edge wedge length (m), 0 for none
	 */
	public static FinThicknessWaveDrag absoluteWedges(double[] y, double[] xLead, double[] xTrail,
			double thickness, double x1, double x3) {
		boolean attachmentBand = AblationConfig.finWaveDragAttachmentBand;
		String key = "W" + Arrays.toString(y) + Arrays.toString(xLead) + Arrays.toString(xTrail)
				+ thickness + "," + x1 + "," + x3 + "," + attachmentBand;
		synchronized (CACHE) {
			FinThicknessWaveDrag cached = CACHE.get(key);
			if (cached != null) {
				return cached;
			}
		}
		double ref = referenceLength(xLead, xTrail);
		double[] ys = scale(y, ref);
		double[] le = scale(xLead, ref);
		double[] te = scale(xTrail, ref);
		double t = thickness / ref;
		double a = x1 / ref;
		double b = x3 / ref;
		// Split strips where the wedges start to meet (chord = x1 + x3, or x1 without a trailing wedge)
		double meet = b > 0 ? a + b : a;
		List<double[]> stations = new ArrayList<>();
		for (int i = 0; i < ys.length; i++) {
			if (i > 0) {
				double c0 = te[i - 1] - le[i - 1];
				double c1 = te[i] - le[i];
				if ((c0 - meet) * (c1 - meet) < 0) {
					double f = (meet - c0) / (c1 - c0);
					stations.add(new double[] { ys[i - 1] + f * (ys[i] - ys[i - 1]),
							le[i - 1] + f * (le[i] - le[i - 1]), te[i - 1] + f * (te[i] - te[i - 1]) });
				}
			}
			stations.add(new double[] { ys[i], le[i], te[i] });
		}
		List<Region> regs = new ArrayList<>();
		double area = 0;
		for (int i = 1; i < stations.size(); i++) {
			double[] s0 = stations.get(i - 1);
			double[] s1 = stations.get(i);
			if (s1[0] - s0[0] < 1e-12) {
				continue;
			}
			area += 0.5 * (s0[2] - s0[1] + s1[2] - s1[1]) * (s1[0] - s0[0]);
			double[] w0 = wedgeLines(s0[1], s0[2], a, b);
			double[] w1 = wedgeLines(s1[1], s1[2], a, b);
			regs.add(new Region(s0[0], s1[0], s0[1], s1[1], w0[0], w1[0], t / a, false, true));
			if (b > 0) {
				regs.add(new Region(s0[0], s1[0], w0[1], w1[1], s0[2], s1[2], -t / b, true, false));
			}
		}
		FinThicknessWaveDrag result = new FinThicknessWaveDrag(regs, area, 1.0, attachmentBand);
		synchronized (CACHE) {
			CACHE.put(key, result);
		}
		return result;
	}

	/** End of the leading wedge and start of the trailing wedge at a station. */
	private static double[] wedgeLines(double le, double te, double x1, double x3) {
		double c = te - le;
		if (x3 <= 0) {
			return new double[] { Math.min(le + x1, te), te };
		}
		if (x1 + x3 <= c) {
			return new double[] { le + x1, te - x3 };
		}
		double ridge = le + c * x1 / (x1 + x3);
		return new double[] { ridge, ridge };
	}

	/**
	 * Fin whose section is a polygon scaled to the local chord at a constant thickness ratio tau
	 * (a double wedge, or a polygon inscribed in a curved section). The drag is scaled by
	 * {@code sectionFactor / K_polygon}, K = c Integral (dt/dx)^2 dx / t^2 being the two-dimensional
	 * (Ackeret) section factor, so that an inscribed polygon stands for its curved section
	 * (16/3 for a biconvex arc).
	 *
	 * @param y             span stations from the root, ascending (m)
	 * @param xLead         leading edge at each station (m)
	 * @param xTrail        trailing edge at each station (m)
	 * @param tau           thickness ratio
	 * @param fraction      chordwise polygon stations, 0 to 1
	 * @param thickness     section thickness at those stations, as a fraction of the maximum
	 * @param sectionFactor exact section factor K, or NaN to use the polygon's own
	 */
	public static FinThicknessWaveDrag scaledSection(double[] y, double[] xLead, double[] xTrail,
			double tau, double[] fraction, double[] thickness, double sectionFactor) {
		boolean attachmentBand = AblationConfig.finWaveDragAttachmentBand;
		String key = "S" + Arrays.toString(y) + Arrays.toString(xLead) + Arrays.toString(xTrail) + tau
				+ Arrays.toString(fraction) + Arrays.toString(thickness) + sectionFactor + "," + attachmentBand;
		synchronized (CACHE) {
			FinThicknessWaveDrag cached = CACHE.get(key);
			if (cached != null) {
				return cached;
			}
		}
		double ref = referenceLength(xLead, xTrail);
		double[] ys = scale(y, ref);
		double[] le = scale(xLead, ref);
		double[] te = scale(xTrail, ref);
		double kPolygon = 0;
		for (int j = 1; j < fraction.length; j++) {
			double df = fraction[j] - fraction[j - 1];
			kPolygon += Math.pow(thickness[j] - thickness[j - 1], 2) / df;
		}
		List<Region> regs = new ArrayList<>();
		double area = 0;
		int ridge = 0;
		for (int j = 1; j < thickness.length; j++) {
			if (thickness[j] > thickness[ridge]) {
				ridge = j;
			}
		}
		for (int i = 1; i < ys.length; i++) {
			if (ys[i] - ys[i - 1] < 1e-12) {
				continue;
			}
			double c0 = te[i - 1] - le[i - 1];
			double c1 = te[i] - le[i];
			area += 0.5 * (c0 + c1) * (ys[i] - ys[i - 1]);
			for (int j = 1; j < fraction.length; j++) {
				double df = fraction[j] - fraction[j - 1];
				double slope = tau * (thickness[j] - thickness[j - 1]) / df;
				if (Math.abs(slope) < 1e-15) {
					continue;
				}
				regs.add(new Region(ys[i - 1], ys[i], le[i - 1] + fraction[j - 1] * c0, le[i] + fraction[j - 1] * c1,
						le[i - 1] + fraction[j] * c0, le[i] + fraction[j] * c1, slope, j > ridge,
						fraction[j - 1] == 0));
			}
		}
		double correction = Double.isNaN(sectionFactor) || kPolygon <= 0 ? 1.0 : sectionFactor / kPolygon;
		FinThicknessWaveDrag result = new FinThicknessWaveDrag(regs, area, correction, attachmentBand);
		synchronized (CACHE) {
			CACHE.put(key, result);
		}
		return result;
	}

	private static double referenceLength(double[] xLead, double[] xTrail) {
		double ref = 0;
		for (int i = 0; i < xLead.length; i++) {
			ref = Math.max(ref, xTrail[i] - xLead[i]);
		}
		return ref > 0 ? ref : 1.0;
	}

	private static double[] scale(double[] v, double ref) {
		double[] out = new double[v.length];
		for (int i = 0; i < v.length; i++) {
			out[i] = v[i] / ref;
		}
		return out;
	}

	// ==================== Linear theory ====================

	/** The k grid: uniform, plus geometric clusters about the edge slopes (and about k = 0). */
	private double[] kGrid() {
		double kMax = BETA_TABLE_MAX;
		List<Double> pts = new ArrayList<>();
		for (int i = 0; i < K_BASE_POINTS; i++) {
			pts.add(K_MIN + (kMax - K_MIN) * i / (K_BASE_POINTS - 1));
		}
		double[] slopes = edgeSlope;
		double ratio = K_CLUSTER_RATIO;
		if (slopes.length > MAX_CLUSTERED_SLOPES) {
			ratio = Math.pow(K_CLUSTER_RATIO, (double) slopes.length / MAX_CLUSTERED_SLOPES);
		}
		for (double s : slopes) {
			for (double e = K_CLUSTER_EPS; e < K_CLUSTER_SPAN; e *= ratio) {
				if (s - e > K_MIN && s - e < kMax) {
					pts.add(s - e);
				}
				if (s + e < kMax) {
					pts.add(Math.max(K_MIN, s + e));
				}
			}
		}
		double[] k = new double[pts.size()];
		for (int i = 0; i < k.length; i++) {
			k[i] = pts.get(i);
		}
		Arrays.sort(k);
		int m = 0;
		for (int i = 0; i < k.length; i++) {
			if (m == 0 || k[i] - k[m - 1] > 1e-12) {
				k[m++] = k[i];
			}
		}
		return Arrays.copyOf(k, m);
	}

	/**
	 * Equivalent-body drags of the cut family x = x0 +- k y (both panels), split by part:
	 * out[0] leading-leading, out[1] trailing-trailing, out[2] the cross term (counted once).
	 */
	private void kernels(double k, double[] out) {
		int nv = vertexX.length;
		double[] bp = new double[2 * nv];
		for (int i = 0; i < nv; i++) {
			bp[2 * i] = vertexX[i] - k * vertexY[i];
			bp[2 * i + 1] = vertexX[i] + k * vertexY[i];
		}
		Arrays.sort(bp);
		int n = 0;
		for (int i = 0; i < bp.length; i++) {
			if (n == 0 || bp[i] - bp[n - 1] > 1e-12) {
				bp[n++] = bp[i];
			}
		}
		double[] sLead = new double[n];
		double[] sTrail = new double[n];
		for (int i = 0; i < n; i++) {
			double l = 0;
			double t = 0;
			for (Region r : regions) {
				double v = r.slope * (r.cutLength(bp[i], k) + r.cutLength(bp[i], -k));
				if (r.trailing) {
					t += v;
				} else {
					l += v;
				}
			}
			sLead[i] = l;
			sTrail[i] = t;
		}
		// Jumps of S'' at the breaks (S'' piecewise constant between them, zero outside)
		double[] jl = new double[n];
		double[] jt = new double[n];
		double prevL = 0;
		double prevT = 0;
		for (int i = 0; i < n; i++) {
			double cl = 0;
			double ct = 0;
			if (i < n - 1) {
				double dx = bp[i + 1] - bp[i];
				cl = (sLead[i + 1] - sLead[i]) / dx;
				ct = (sTrail[i + 1] - sTrail[i]) / dx;
			}
			jl[i] = cl - prevL;
			jt[i] = ct - prevT;
			prevL = cl;
			prevT = ct;
		}
		double ll = 0;
		double tt = 0;
		double lt = 0;
		for (int p = 0; p < n; p++) {
			for (int q = p + 1; q < n; q++) {
				double g = g(bp[q] - bp[p]);
				ll += jl[p] * jl[q] * g;
				tt += jt[p] * jt[q] * g;
				lt += (jl[p] * jt[q] + jt[p] * jl[q]) * g;
			}
		}
		out[0] = 2 * ll / (2 * Math.PI);
		out[1] = 2 * tt / (2 * Math.PI);
		out[2] = lt / (2 * Math.PI);
	}

	private static double g(double u) {
		double a = Math.abs(u);
		return a > 0 ? 0.5 * a * a * Math.log(a) - 0.75 * a * a : 0.0;
	}

	/**
	 * (2 / pi) Integral_0^beta D(k) dk / sqrt(beta^2 - k^2), D linear between grid points, of the
	 * two functions d0 and d1 on the same k grid, into out[0] and out[1]. The arcsines and square
	 * roots of the grid, the costly part, are shared; each sum takes its terms in the same order as
	 * it would alone.
	 */
	private static void machAverage(double[] k, double[] d0, double[] d1, double beta, double[] out) {
		if (beta <= k[0]) {
			out[0] = d0[0];
			out[1] = d1[0];
			return;
		}
		double sum0 = 0;
		double sum1 = 0;
		double sPrev = Math.sqrt(beta * beta - k[0] * k[0]);
		double aPrev = Math.asin(k[0] / beta);
		sum0 += d0[0] * aPrev;
		sum1 += d1[0] * aPrev;
		for (int i = 0; i < k.length - 1 && k[i] < beta; i++) {
			double a = k[i];
			double b = Math.min(k[i + 1], beta);
			double aNext = Math.asin(b / beta);
			double sNext = Math.sqrt(Math.max(beta * beta - b * b, 0.0));
			double slope0 = (d0[i + 1] - d0[i]) / (k[i + 1] - k[i]);
			double intercept0 = d0[i] - slope0 * a;
			sum0 += intercept0 * (aNext - aPrev) - slope0 * (sNext - sPrev);
			double slope1 = (d1[i + 1] - d1[i]) / (k[i + 1] - k[i]);
			double intercept1 = d1[i] - slope1 * a;
			sum1 += intercept1 * (aNext - aPrev) - slope1 * (sNext - sPrev);
			aPrev = aNext;
			sPrev = sNext;
		}
		out[0] = sum0 * 2 / Math.PI;
		out[1] = sum1 * 2 / Math.PI;
	}

	private static double[] cumulative(double[] w) {
		double[] c = new double[w.length];
		for (int j = 1; j < w.length; j++) {
			c[j] = c[j - 1] + 0.5 * BETA_STEP * (w[j - 1] + w[j]);
		}
		return c;
	}

	// ==================== Queries ====================

	/** Linear-theory value of a share at beta, without the edge-sonic averaging. */
	private static double linear(double[] w, double beta) {
		double end = (w.length - 1) * BETA_STEP;
		if (beta >= end) {
			return w[w.length - 1] * end / beta;
		}
		double pos = beta / BETA_STEP;
		int j = (int) pos;
		double f = pos - j;
		return w[j] + f * (w[j + 1] - w[j]);
	}

	/** Running integral of a share from 0 to beta. */
	private static double integral(double[] w, double[] c, double beta) {
		double end = (w.length - 1) * BETA_STEP;
		if (beta >= end) {
			return c[c.length - 1] + w[w.length - 1] * end * Math.log(beta / end);
		}
		double pos = beta / BETA_STEP;
		int j = (int) pos;
		double h = (pos - j) * BETA_STEP;
		return c[j] + h * (w[j] + 0.5 * h * (w[j + 1] - w[j]) / BETA_STEP);
	}

	/**
	 * Half-width in beta of the averaging window: half of each edge's nonlinear band at its centre,
	 * fading to zero two half-widths away, the largest over the edges; the window [beta - delta,
	 * beta + delta] stays within the supersonic range (with {@link AblationConfig#finWaveDragAttachmentBand}
	 * off, within half of beta).
	 * <p>
	 * The band is the transonic band |M_n^2 - 1| &lt; ((gamma + 1) theta_n)^(2/3) of the edge. With
	 * {@link AblationConfig#finWaveDragAttachmentBand} a leading edge's band extends up to the Mach number
	 * at which the wedge in its normal plane, half-angle theta_n, can carry an attached shock,
	 * theta_max(M_n) = theta_n (NACA Report 1135): until the shock attaches the flow at the edge is
	 * mixed, "physically similar to the flow over two-dimensional wings at high subsonic Mach numbers"
	 * (E.S. Love, NACA Report 1238, p. 7), whatever linear theory says. For a thin edge the two coincide
	 * to the order of the small-disturbance theory (Vincenti and Wagoner, NACA TN 2339: attachment at
	 * (M^2 - 1) / ((gamma + 1) theta)^(2/3) = 1.19); for the 17-60 deg normal-plane wedges of thick delta
	 * wings and plate-fin bevels the exact attachment Mach number is far above the small-disturbance
	 * band (M_n 1.6 at 15 deg, 2.0 at 23 deg, never above 45.6 deg). The window averages an edge's own
	 * kink, at its sonic condition beta = |dx/dy|; an edge whose kink lies beyond the window's reach does
	 * not set the window (it fades out, C1, over one further window width). Without that, a short edge
	 * nearly aligned with the flow (a tip fairing; sonic only at M 15 and more) would set the window of
	 * the whole fin through its wide but irrelevant band.
	 */
	double averagingHalfWidth(double beta) {
		if (!attachmentBand) {
			double delta = 0;
			for (int i = 0; i < bandLo.length; i++) {
				delta = Math.max(delta, bandHalfWidth(i, beta));
			}
			return Math.min(delta, 0.5 * beta);
		}
		double delta = 0;
		for (int i = 0; i < bandLo.length; i++) {
			double d = Double.isInfinite(bandHi[i]) ? beta : Math.min(bandHalfWidth(i, beta), beta);
			// The window smooths the edge's own kink, at its sonic condition beta = s: an edge whose kink lies
			// beyond the window's reach does not set it (fading out, C1, over one more window width)
			double reach = Math.abs(beta - edgeSlope[i]);
			if (reach > d) {
				double x = Math.min((reach - d) / Math.max(d, 1e-300), 1.0);
				d *= 1 - x * x * (3 - 2 * x);
			}
			delta = Math.max(delta, d);
		}
		return delta;
	}

	/** Half-width of edge i's window at beta: half its band at the band's centre, zero two half-widths away. */
	private double bandHalfWidth(int i, double beta) {
		double lo = bandLo[i];
		double hi = bandHi[i];
		double half = 0.5 * (hi - lo);
		if (half <= 0) {
			return 0.0;
		}
		double u = (beta - 0.5 * (hi + lo)) / (2 * half);
		return Math.abs(u) < 1 ? half * (1 - u * u) * (1 - u * u) : 0.0;
	}

	/**
	 * Mach number above which an oblique shock can stay attached to a wedge of half-angle theta,
	 * theta_max(M) = theta (NACA Report 1135, gamma 1.4); infinite above the limiting 45.6 deg.
	 */
	static double attachmentMach(double theta) {
		double hi = 1e3;
		if (ObliqueShockSolver.maxDeflectionAngle(hi) <= theta) {
			return Double.POSITIVE_INFINITY;
		}
		double lo = 1.0;
		for (int it = 0; it < 60; it++) {
			double m = 0.5 * (lo + hi);
			if (ObliqueShockSolver.maxDeflectionAngle(m) < theta) {
				lo = m;
			} else {
				hi = m;
			}
		}
		return 0.5 * (lo + hi);
	}

	/** The {@link AblationConfig#finWaveDragAttachmentBand} state this drag was built with. */
	boolean attachmentBand() {
		return attachmentBand;
	}

	private double share(double[] w, double[] c, double beta) {
		double delta = averagingHalfWidth(beta);
		if (delta < 1e-9) {
			return linear(w, beta);
		}
		return (integral(w, c, beta + delta) - integral(w, c, beta - delta)) / (2 * delta);
	}

	/** Wave drag of the leading-edge regions' share, on the panel planform area. */
	public double leadingPlanformCD(double beta) {
		return share(wLead, cLead, beta) / (2 * panelArea);
	}

	/** Wave drag of the trailing-edge regions' share, on the panel planform area. */
	public double trailingPlanformCD(double beta) {
		return share(wTrail, cTrail, beta) / (2 * panelArea);
	}

	/** Thickness wave drag of the panel, on its planform area. */
	public double planformCD(double beta) {
		return leadingPlanformCD(beta) + trailingPlanformCD(beta);
	}

	/** Linear-theory drag of the leading-edge regions' share, without the edge-sonic averaging, on the planform area. */
	public double linearLeadingPlanformCD(double beta) {
		return linear(wLead, beta) / (2 * panelArea);
	}

	/**
	 * The largest lift, at this or any lower supersonic Mach number, that the edge-sonic averaging
	 * has given the leading share over linear theory, on the planform area: the nonlinear edge drag
	 * the averaged share already carries on the way to the sonic leading edge. Continuous and, to the
	 * beta grid's resolution, non-decreasing in beta.
	 */
	public double leadingAveragingLiftPlanformCD(double beta) {
		int j = (int) Math.min(Math.max(Math.floor(beta / BETA_STEP), 0), liftLead.length - 1);
		double lift = Math.max(liftLead[j], share(wLead, cLead, beta) - linear(wLead, beta));
		return Math.max(lift, 0.0) / (2 * panelArea);
	}

	/** Linear-theory thickness wave drag, without the edge-sonic averaging, on the planform area. */
	public double linearPlanformCD(double beta) {
		return (linear(wLead, beta) + linear(wTrail, beta)) / (2 * panelArea);
	}
}
