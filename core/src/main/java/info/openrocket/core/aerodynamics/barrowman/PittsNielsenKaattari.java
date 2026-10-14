package info.openrocket.core.aerodynamics.barrowman;

import info.openrocket.core.util.MathUtil;

/**
 * Fin-body interference factors after Pitts, Nielsen &amp; Kaattari, "Lift and Center of
 * Pressure of Wing-Body-Tail Combinations at Subsonic, Transonic, and Supersonic Speeds",
 * NACA Report 1307 (1957).
 * <p>
 * Report 1307 defines K_W(B), the lift of the wing panels in the presence of the body, and
 * K_B(W), the lift carried over onto the body, both relative to the exposed panels joined
 * into a wing alone. Its slender-body expressions (eqs. 18 and 21) depend only on
 * tau = r / s_m (body radius over body-plus-fin semispan). The report recommends the
 * slender-body K_W(B) at every speed; K_B(W) has a significant Mach dependence, because at
 * supersonic speed the panel's pressure field reaches the body only inside the Mach cones
 * from the root chord (its figure 4), so how much of it lands on the body depends on
 * beta d / c_r and on how far the body extends behind the panel.
 * <p>
 * {@link #supersonicCarryOver} evaluates that supersonic carry-over with the report's
 * planar model: the body collapsed to a strip of width d at zero incidence next to the panel
 * root, loaded by the linear-theory corner flow of the panel (eq. 23 for supersonic, eq. 25
 * for subsonic leading edges) over the region between the Mach lines from the root leading
 * and trailing edges. The report gives the two limits of a body that ends at the panel
 * trailing edge (upper limit c_r, eqs. 30-31) and one that extends past the region of
 * influence (upper limit c_r + beta eta, eqs. 24 and 26); here the upper limit is the
 * actual body end behind the root chord, which reduces to those two limits.
 * The report restricts the supersonic result to beta A (1 + lambda) (1 / (beta m) + 1) &gt;= 4
 * (eq. 22, panel tip effects outside the carry-over region) and uses the slender-body
 * K_B(W) below that.
 * <p>
 * {@link #computeF_WB} and {@link #computeF_BW} are the earlier Mach corrections to the
 * Barrowman 1 + tau factor; FinSetCalc no longer uses them.
 */
public class PittsNielsenKaattari {

	/** Lower edge of transonic blend region */
	private static final double M_BLEND_LOW = 0.9;
	/** Upper edge of transonic blend region */
	private static final double M_BLEND_HIGH = 1.2;

	/** Largest tau evaluated; the closed form is 0/0 at tau = 1, where K_W(B) tends to 2. */
	private static final double TAU_MAX = 0.98;

	/**
	 * Mach correction to the Barrowman 1 + tau interference factor for the fin panels in the
	 * presence of the body.
	 *
	 * @param mach         freestream or local Mach number
	 * @param bodyRadius   radius of parent body tube at fin root
	 * @param finSemispan  exposed fin semispan (tip radius - root radius)
	 * @param rootChord    fin root chord length (not used by the slender-body K_W(B))
	 * @param sweepAngleLE leading edge sweep angle (not used by the slender-body K_W(B))
	 * @return correction factor in (0.9, 1.0]
	 */
	public static double computeF_WB(double mach, double bodyRadius, double finSemispan,
									  double rootChord, double sweepAngleLE) {
		if (mach <= M_BLEND_LOW || bodyRadius <= 0 || finSemispan <= 0) {
			return 1.0;
		}
		double tau = bodyRadius / (bodyRadius + finSemispan);
		double ratio = kWBSlenderBody(tau) / (1 + tau);
		double s = TransonicSimilarity.smoothstep((mach - M_BLEND_LOW) / (M_BLEND_HIGH - M_BLEND_LOW));
		return 1.0 + s * (ratio - 1.0);
	}

	/**
	 * Mach correction for body carry-over. The Barrowman baseline has no carry-over term,
	 * so there is nothing to correct and the factor is 1 at every Mach number.
	 *
	 * @param mach        freestream or local Mach number
	 * @param bodyRadius  radius of parent body tube at fin root
	 * @param finSemispan exposed fin semispan
	 * @param rootChord   fin root chord length
	 * @return 1.0
	 */
	public static double computeF_BW(double mach, double bodyRadius, double finSemispan,
									  double rootChord) {
		return 1.0;
	}

	/**
	 * Slender-body K_W(B), NACA Report 1307:
	 * <pre>
	 * K_W(B) = (2/pi) [ (1 + tau^4) (atan((1/tau - tau)/2)/2 + pi/4)
	 *                   - tau^2 ((1/tau - tau) + 2 atan(tau)) ] / (1 - tau)^2
	 * </pre>
	 * It is 1 for a vanishing body and tends to 2 as the panels shrink to nothing.
	 *
	 * @param tau body radius over body-plus-fin semispan, r / s_m
	 * @return K_W(B)
	 */
	public static double kWBSlenderBody(double tau) {
		double t = MathUtil.clamp(tau, 0.0, TAU_MAX);
		if (t < 1e-9) {
			return 1.0;
		}
		double a = 1.0 / t - t;
		double num = (1 + Math.pow(t, 4)) * (0.5 * Math.atan(0.5 * a) + Math.PI / 4)
				- t * t * (a + 2 * Math.atan(t));
		return 2.0 / Math.PI * num / MathUtil.pow2(1 - t);
	}

	/**
	 * Slender-body K_B(W), NACA Report 1307: the slender-body lift of the combination less
	 * that of the body alone is (1 + tau)^2 times the wing-alone lift, so
	 * K_B(W) = (1 + tau)^2 - K_W(B).
	 *
	 * @param tau body radius over body-plus-fin semispan, r / s_m
	 * @return K_B(W)
	 */
	public static double kBWSlenderBody(double tau) {
		double t = MathUtil.clamp(tau, 0.0, TAU_MAX);
		return MathUtil.pow2(1 + t) - kWBSlenderBody(t);
	}

	/** Gauss-Legendre order of each axis of the carry-over quadrature. */
	private static final int GAUSS_ORDER = 16;
	private static final double[] GAUSS_NODE = new double[GAUSS_ORDER];
	private static final double[] GAUSS_WEIGHT = new double[GAUSS_ORDER];

	static {
		// Nodes on [0, 1] from Newton iteration on the Legendre polynomial
		// (Abramowitz &amp; Stegun 25.4.29).
		int n = GAUSS_ORDER;
		for (int i = 0; i < n; i++) {
			double x = Math.cos(Math.PI * (i + 0.75) / (n + 0.5));
			double dp = 0;
			for (int iter = 0; iter < 100; iter++) {
				double p0 = 1;
				double p1 = x;
				for (int k = 2; k <= n; k++) {
					double p2 = ((2 * k - 1) * x * p1 - (k - 1) * p0) / k;
					p0 = p1;
					p1 = p2;
				}
				dp = n * (x * p1 - p0) / (x * x - 1);
				double dx = p1 / dp;
				x -= dx;
				if (Math.abs(dx) < 1e-15) {
					break;
				}
			}
			GAUSS_NODE[i] = 0.5 * (1 - x);
			GAUSS_WEIGHT[i] = 1.0 / ((1 - x * x) * dp * dp);
		}
	}

	/** Leading edges within this fraction of sonic use the sonic-edge limit of eq. 25. */
	private static final double SONIC_EDGE_BAND = 1e-4;

	/**
	 * Supersonic lift carried over onto the body by one panel, NACA Report 1307 eq. 23
	 * (supersonic leading edge, beta m &gt; 1) or eq. 25 (subsonic leading edge, beta m &lt; 1),
	 * with m = cot(Lambda_LE). In the report's coordinates (figure 4(b)) xi runs aft from the
	 * root leading edge and eta inboard from the root over the body strip 0 &lt; eta &lt; d;
	 * the carry-over region lies between the Mach lines xi = beta eta and
	 * xi = c_r + beta eta from the root leading and trailing edges, and is cut at
	 * xi = c_r + afterbody where the body ends. A body that ends ahead of the root trailing
	 * edge (a panel overhanging the body end, negative afterbody) also cuts the region along
	 * the root chord; one that ends ahead of the root leading edge carries nothing.
	 * <p>
	 * Written with n = tan(Lambda_LE) = 1/m, so an unswept edge (m infinite) is regular:
	 * <pre>
	 * eq. 23:  L / (q alpha) = 4 / (pi sqrt(beta^2 - n^2)) Int Int acos[(n xi / beta + beta eta) / (n eta + xi)]
	 * eq. 25:  L / (q alpha) = 8 sqrt(beta) / (pi (beta + n)) Int Int sqrt(xi / beta - eta) / sqrt(xi + n eta)
	 * </pre>
	 * Both tend to (4 / (pi beta)) Int Int sqrt((xi - beta eta) / (xi + beta eta)) at the sonic edge.
	 *
	 * @param beta      sqrt(M^2 - 1), positive
	 * @param tanLE     tangent of the panel leading-edge sweep, &gt;= 0
	 * @param diameter  body diameter d at the panel root
	 * @param rootChord panel root chord c_r
	 * @param afterbody body length behind the root trailing edge (infinite for a long afterbody, negative
	 *                  where the panel overhangs the body end)
	 * @return {lift / (q alpha) of one panel's carry-over in units of length squared, its
	 *         center of pressure measured aft from the root leading edge}
	 */
	public static double[] supersonicCarryOver(double beta, double tanLE, double diameter,
			double rootChord, double afterbody) {
		if (!(beta > 0) || !(diameter > 0) || !(rootChord > 0)) {
			return new double[] { 0, 0 };
		}
		return CARRY_OVER_CACHE.get().get(beta, tanLE, diameter, rootChord, afterbody);
	}

	/**
	 * Recent carry-over results of this thread, keyed by the exact bits of all five inputs.
	 * The quadrature costs 256-512 arc cosines and the same inputs recur: a simulation
	 * evaluates each step's first RK4 stage again to store its data, and a sweep over angle
	 * of attack or roll at one Mach number repeats them for every point. The result is a
	 * pure function of the inputs, so reusing it cannot depend on evaluation order; the
	 * cache is per thread, so concurrent simulations share nothing.
	 */
	private static final ThreadLocal<CarryOverCache> CARRY_OVER_CACHE = ThreadLocal.withInitial(CarryOverCache::new);

	private static final class CarryOverCache {
		private static final int SIZE = 8;
		private final long[] keys = new long[5 * SIZE];
		private final double[] lift = new double[SIZE];
		private final double[] xcp = new double[SIZE];
		private int count;
		private int next;

		double[] get(double beta, double tanLE, double diameter, double rootChord, double afterbody) {
			long k0 = Double.doubleToRawLongBits(beta);
			long k1 = Double.doubleToRawLongBits(tanLE);
			long k2 = Double.doubleToRawLongBits(diameter);
			long k3 = Double.doubleToRawLongBits(rootChord);
			long k4 = Double.doubleToRawLongBits(afterbody);
			for (int i = 0; i < count; i++) {
				int o = 5 * i;
				if (keys[o] == k0 && keys[o + 1] == k1 && keys[o + 2] == k2 && keys[o + 3] == k3
						&& keys[o + 4] == k4) {
					return new double[] { lift[i], xcp[i] };
				}
			}
			double[] r = computeSupersonicCarryOver(beta, tanLE, diameter, rootChord, afterbody);
			int o = 5 * next;
			keys[o] = k0;
			keys[o + 1] = k1;
			keys[o + 2] = k2;
			keys[o + 3] = k3;
			keys[o + 4] = k4;
			lift[next] = r[0];
			xcp[next] = r[1];
			next = (next + 1) % SIZE;
			if (count < SIZE) {
				count++;
			}
			return r;
		}
	}

	/** Uncached {@link #supersonicCarryOver} for positive beta, diameter and root chord. */
	private static double[] computeSupersonicCarryOver(double beta, double tanLE, double diameter,
			double rootChord, double afterbody) {
		double n = Math.max(tanLE, 0);
		double after = Math.max(afterbody, -rootChord);
		boolean subsonicEdge = n >= beta * (1 - SONIC_EDGE_BAND);

		// The strip ends at eta = d or where the region closes against the body end
		double etaMax = Math.min(diameter, (rootChord + after) / beta);
		// The upper xi limit switches from c_r + beta eta to c_r + afterbody at eta = afterbody / beta
		double etaKink = after / beta;

		double[] sums = new double[2];
		if (etaKink > 0 && etaKink < etaMax) {
			integrateStrip(0, etaKink, beta, n, rootChord, after, subsonicEdge, sums);
			integrateStrip(etaKink, etaMax, beta, n, rootChord, after, subsonicEdge, sums);
		} else {
			integrateStrip(0, etaMax, beta, n, rootChord, after, subsonicEdge, sums);
		}

		double factor = subsonicEdge
				? 8 * Math.sqrt(beta) / (Math.PI * (beta + n))
				: 4 / (Math.PI * Math.sqrt(beta * beta - n * n));
		double lift = factor * sums[0];
		double xcp = sums[0] > 0 ? sums[1] / sums[0] : 0.5 * rootChord;
		return new double[] { lift, xcp };
	}

	private static void integrateStrip(double eta0, double eta1, double beta, double n,
			double rootChord, double after, boolean subsonicEdge, double[] sums) {
		double deta = eta1 - eta0;
		if (deta <= 0) {
			return;
		}
		for (int i = 0; i < GAUSS_ORDER; i++) {
			double eta = eta0 + deta * GAUSS_NODE[i];
			double xiLow = beta * eta;
			double xiHigh = rootChord + Math.min(beta * eta, after);
			double range = xiHigh - xiLow;
			if (range <= 0) {
				continue;
			}
			double inner = 0;
			double innerMoment = 0;
			for (int j = 0; j < GAUSS_ORDER; j++) {
				// xi = xiLow + range t^2 removes the square-root behaviour at the Mach line
				double t = GAUSS_NODE[j];
				double xi = xiLow + range * t * t;
				double f = subsonicEdge
						? Math.sqrt(Math.max(xi / beta - eta, 0)) / Math.sqrt(xi + n * eta)
						: Math.acos(MathUtil.clamp((n * xi / beta + beta * eta) / (n * eta + xi), -1, 1));
				double w = GAUSS_WEIGHT[j] * 2 * range * t * f;
				inner += w;
				innerMoment += w * xi;
			}
			sums[0] += GAUSS_WEIGHT[i] * deta * inner;
			sums[1] += GAUSS_WEIGHT[i] * deta * innerMoment;
		}
	}

	/**
	 * Report 1307 applicability parameter of the supersonic carry-over, eq. 22:
	 * beta A (1 + lambda) (1 / (beta m) + 1), with A the aspect ratio of the two exposed
	 * panels joined and m = cot(Lambda_LE). The supersonic result applies where it is at
	 * least 4; below that, panel tip effects reach the carry-over region and the report
	 * uses the slender-body K_B(W).
	 *
	 * @param beta        sqrt(M^2 - 1)
	 * @param aspectRatio aspect ratio of the exposed wing (two panels joined)
	 * @param taper       taper ratio lambda = c_t / c_r
	 * @param tanLE       tangent of the leading-edge sweep (1 / m)
	 * @return the applicability parameter
	 */
	public static double supersonicApplicability(double beta, double aspectRatio, double taper,
			double tanLE) {
		if (!(beta > 0)) {
			return 0;
		}
		return beta * aspectRatio * (1 + taper) * (Math.max(tanLE, 0) / beta + 1);
	}
}
