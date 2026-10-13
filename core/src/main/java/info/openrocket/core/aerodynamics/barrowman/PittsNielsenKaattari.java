package info.openrocket.core.aerodynamics.barrowman;

import info.openrocket.core.util.MathUtil;

/**
 * Fin-body interference factors after Pitts, Nielsen &amp; Kaattari, "Lift and Center of
 * Pressure of Wing-Body-Tail Combinations at Subsonic, Transonic, and Supersonic Speeds",
 * NACA Report 1307 (1957).
 * <p>
 * Report 1307 defines K_W(B), the lift of the wing panels in the presence of the body, and
 * K_B(W), the lift carried over onto the body, both relative to the exposed panels joined
 * into a wing alone. Its slender-body expressions depend only on tau = r / s_m (body radius
 * over body-plus-fin semispan). The report finds the slender-body K_W(B) adequate at
 * subsonic, transonic and supersonic speeds alike (linear theory changes it by only a few
 * percent), and recommends it everywhere; only K_B(W) has a significant Mach dependence,
 * through the Mach-cone footprint of the panel root on the afterbody.
 * <p>
 * The Barrowman fin model this corrects uses 1 + tau, which is Barrowman's approximation to
 * the slender-body K_W(B), and it carries no body carry-over term at all. The Mach
 * correction here is therefore:
 * <ul>
 * <li>F_WB: below M 0.9 exactly 1, so subsonic results are Barrowman's; through the
 * transonic range it blends (C1) to K_W(B)_sb / (1 + tau), so from M 1.2 the fin uses the
 * exact slender-body K_W(B) that Report 1307 recommends.</li>
 * <li>F_BW: 1 at every Mach. There is no K_B(W) in the baseline to correct, and a
 * multiplier below one would wrongly scale K_W(B) by a carry-over reduction.</li>
 * </ul>
 * The slender-body K_B(W) is provided for reference but is not added to the fin lift.
 * <p>
 * Reference implementation, not wired into the production model: FinSetCalc applies
 * Barrowman's 1 + tau at every Mach. 1 + tau is Barrowman's approximation to the
 * slender-body K_W(B) and stays within 3.6 % of it at every tau (K_W(B) / (1 + tau) is
 * 0.979, 0.964, 0.967 and 0.993 at tau = 0.1, 0.35, 0.5 and 0.9), so F_WB would change the
 * fin lift by at most 3.6 %. What the baseline lacks is the body carry-over K_B(W), not a
 * choice between bounds. These factors are to be applied together with the supersonic
 * K_B(W) once that is implemented.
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
}
