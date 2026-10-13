package info.openrocket.core.aerodynamics.barrowman;

/**
 * Kantrowitz limit computation for ring fin (tube fin) flow starting.
 * <p>
 * A ring fin (annular duct) has two distinct supersonic flow regimes:
 * <ul>
 *   <li><b>Spilled (unstarted)</b>: The bow shock stands off the inlet and
 *       the flow cannot pass through the annulus supersonically. High drag.</li>
 *   <li><b>Started</b>: The shock is swallowed and the internal flow is
 *       supersonic (with possible internal shock train). Much lower drag.</li>
 * </ul>
 * <p>
 * The Kantrowitz criterion determines the minimum freestream Mach number
 * at which the inlet can start. It requires that the flow, after passing
 * through a normal shock at the inlet lip, can still accelerate through
 * the minimum area (throat) isentropically.
 * <p>
 * Reference: Kantrowitz, A. and Donaldson, C. (1945). "Preliminary Investigation
 * of Supersonic Diffusers." NACA ACR L5D20 (later NACA WR L-713).
 * <p>
 * Reference implementation: the production tube-fin model ({@link TubeFinSetCalc}) does not
 * use it, since a straight bore starts at M 1.001 and its unstarted range adds negligible drag.
 *
 * @see FinSetCalc
 */
public final class KantrowitzLimit {

	private static final double GAMMA = 1.4;

	private KantrowitzLimit() {
		// utility class
	}

	/**
	 * Compute the Kantrowitz starting Mach number of an axisymmetric inlet with a
	 * centre-body: the capture area is the full circle of radius rOuter and the
	 * throat is the annulus left between the centre-body (radius rInner) and the
	 * cowl, so A_throat / A_capture = (rOuter² - rInner²) / rOuter².
	 *
	 * @param rInner centre-body radius at the throat
	 * @param rOuter cowl (capture) radius
	 * @return starting Mach number, or Double.POSITIVE_INFINITY if the inlet cannot start
	 */
	public static double computeStartMach(double rInner, double rOuter) {
		return computeStartMach(rInner, rOuter, GAMMA);
	}

	/**
	 * Compute the Kantrowitz starting Mach number of an axisymmetric inlet with a
	 * centre-body (see {@link #computeStartMach(double, double)}) for the given gamma.
	 *
	 * @param rInner centre-body radius at the throat
	 * @param rOuter cowl (capture) radius
	 * @param gamma  ratio of specific heats
	 * @return starting Mach number, or Double.POSITIVE_INFINITY if the inlet cannot start
	 */
	public static double computeStartMach(double rInner, double rOuter, double gamma) {
		if (rOuter <= rInner || rInner < 0 || rOuter <= 0) {
			return Double.POSITIVE_INFINITY;
		}
		return computeStartMachForAreaRatio((rOuter * rOuter - rInner * rInner) / (rOuter * rOuter), gamma);
	}

	/**
	 * Compute the Kantrowitz starting Mach number for a duct with the given
	 * throat-to-capture area ratio: the Mach number at which
	 * {@link #kantrowitzFunction(double, double)} equals A_throat / A_capture.
	 * A duct without contraction (ratio 1, e.g. a straight tube bore) starts as
	 * soon as the flow is supersonic.
	 *
	 * @param throatToCaptureRatio A_throat / A_capture
	 * @param gamma                ratio of specific heats
	 * @return starting Mach number, or Double.POSITIVE_INFINITY if the duct cannot start
	 */
	public static double computeStartMachForAreaRatio(double throatToCaptureRatio, double gamma) {
		if (!(throatToCaptureRatio > 0)) {
			return Double.POSITIVE_INFINITY;
		}

		// The Kantrowitz function decreases monotonically from 1 at M=1 to its
		// hypersonic limit, so bisect on [1, 20].
		double mLow = 1.001;
		double mHigh = 20.0;

		double fLow = kantrowitzFunction(mLow, gamma);
		double fHigh = kantrowitzFunction(mHigh, gamma);

		// If the contraction ratio is above the M=1 limit, inlet can always start
		if (throatToCaptureRatio >= fLow) {
			return mLow;
		}

		// If the contraction ratio is below the high-Mach limit, inlet cannot start
		if (throatToCaptureRatio <= fHigh) {
			return Double.POSITIVE_INFINITY;
		}

		// Bisection
		for (int i = 0; i < 100; i++) {
			double mMid = 0.5 * (mLow + mHigh);
			double fMid = kantrowitzFunction(mMid, gamma);

			if (Math.abs(fMid - throatToCaptureRatio) < 1e-10) {
				return mMid;
			}

			if (fMid > throatToCaptureRatio) {
				mLow = mMid;
			} else {
				mHigh = mMid;
			}
		}

		return 0.5 * (mLow + mHigh);
	}

	/**
	 * Compute the Kantrowitz function: the smallest throat-to-capture area
	 * ratio that still passes the flow captured behind a normal shock at the
	 * inlet face (Kantrowitz &amp; Donaldson 1945):
	 * <pre>
	 *   A_throat / A_capture = (A* / A)(M) / (p02 / p01)(M)
	 * </pre>
	 * The captured mass flow sets A* at the free-stream total pressure; behind
	 * the shock the total pressure is lower, so the sonic throat must be larger
	 * by p01/p02. The ratio falls from 1 at M = 1 to about 0.6 (gamma = 1.4)
	 * as M → ∞.
	 *
	 * @param mach  freestream Mach number (must be &gt; 1)
	 * @param gamma ratio of specific heats
	 * @return Kantrowitz function value (0 &lt; f &lt;= 1)
	 */
	public static double kantrowitzFunction(double mach, double gamma) {
		if (mach <= 1.0) {
			return 1.0;
		}

		double M2 = mach * mach;
		double gp1 = gamma + 1.0;
		double gm1 = gamma - 1.0;

		// Isentropic A*/A for the upstream Mach:
		// A*/A = M * ((2/(gp1)) * (1 + (gm1/2)*M^2))^(-(gp1)/(2*gm1))
		double isentropicAstarOverA = mach
				* Math.pow((2.0 / gp1) * (1.0 + gm1 / 2.0 * M2),
						-(gp1 / (2.0 * gm1)));

		// Total pressure ratio across normal shock (p02/p01):
		// p02/p01 = [((gp1)*M^2) / ((gm1)*M^2 + 2)]^(gamma/(gamma-1))
		//           * [gp1 / (2*gamma*M^2 - gm1)]^(1/(gamma-1))
		double p0ratio = Math.pow(gp1 * M2 / (gm1 * M2 + 2.0), gamma / gm1)
				* Math.pow(gp1 / (2.0 * gamma * M2 - gm1), 1.0 / gm1);

		return isentropicAstarOverA / p0ratio;
	}
}
