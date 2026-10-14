package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AblationConfig;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.aerodynamics.SupersonicTestRockets;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.util.BaseTestCase;

/**
 * Busemann's second-order supersonic lift of a section that thickens from a sharp leading edge
 * to a blunt base ({@code AblationConfig.secondOrderFinThicknessLift},
 * {@code FinSetCalc.supersonicCNa1}).
 * <p>
 * Busemann's expansion of the surface pressure in the flow deflection delta,
 * Cp = C1 delta + C2 delta^2 + ..., with C1 = 2 / beta and
 * C2 = ((gamma + 1) M^4 - 4 beta^2) / (4 beta^4) (Busemann, Luftfahrtforschung 12, 1935;
 * Liepmann &amp; Roshko, "Elements of Gasdynamics", 1957, the second-order theory of the
 * chapter on two-dimensional supersonic flow), is the Taylor expansion of the exact
 * oblique-shock pressure for a compression and of the Prandtl-Meyer pressure for an
 * expansion; the two agree to second order, and the entropy of the shock enters at the third.
 * The exact relations used here are those of NACA Report 1135 (Ames Research Staff, 1953):
 * the oblique-shock deflection, wave angle and pressure ratio, and the Prandtl-Meyer function
 * with the isentropic pressure ratio. This test checks
 * <ul>
 * <li>the exact relations against values tabulated in Report 1135's charts and tables,</li>
 * <li>C1 and C2 against the symmetric and antisymmetric parts of the exact pressure at small
 * deflection, and</li>
 * <li>the lift-curve slope of the Basic Finner's single-wedge fin section (faces at
 * theta = t / (2 c) = 0.04 rad to the chord, ADA636861) by shock-expansion theory against
 * the model's 4 / beta + 4 C2 theta, and that FinSetCalc applies exactly that ratio.</li>
 * </ul>
 */
public class BusemannThicknessLiftTest extends BaseTestCase {

	private static final double GAMMA = 1.4;

	/** Weak-solution oblique-shock wave angle for upstream Mach m and deflection delta, by bisection. */
	static double waveAngle(double m, double delta) {
		double lo = Math.asin(1 / m);
		double hi = Math.PI / 2;
		// The weak solution lies between the Mach angle and the angle of maximum deflection
		double best = lo;
		double bestTheta = -1;
		for (int i = 0; i <= 2000; i++) {
			double b = lo + (hi - lo) * i / 2000.0;
			double t = deflection(m, b);
			if (t > bestTheta) {
				bestTheta = t;
				best = b;
			}
		}
		hi = best;
		for (int i = 0; i < 200; i++) {
			double mid = 0.5 * (lo + hi);
			if (deflection(m, mid) < delta) {
				lo = mid;
			} else {
				hi = mid;
			}
		}
		return 0.5 * (lo + hi);
	}

	/** Report 1135 theta-beta-M relation: tan(delta) = 2 cot(b) (M^2 sin^2 b - 1) / (M^2 (gamma + cos 2b) + 2). */
	private static double deflection(double m, double b) {
		double s = Math.sin(b);
		return Math.atan(2 / Math.tan(b) * (m * m * s * s - 1) / (m * m * (GAMMA + Math.cos(2 * b)) + 2));
	}

	/** Oblique-shock static pressure ratio, Report 1135. */
	static double shockPressureRatio(double m, double delta) {
		double s = Math.sin(waveAngle(m, delta));
		return 1 + 2 * GAMMA / (GAMMA + 1) * (m * m * s * s - 1);
	}

	/** Prandtl-Meyer function nu(M), Report 1135. */
	static double prandtlMeyer(double m) {
		double g = (GAMMA + 1) / (GAMMA - 1);
		double b = Math.sqrt(m * m - 1);
		return Math.sqrt(g) * Math.atan(Math.sqrt(1 / g) * b) - Math.atan(b);
	}

	/** Isentropic pressure ratio of a Prandtl-Meyer expansion by delta from Mach m. */
	static double expansionPressureRatio(double m, double delta) {
		double target = prandtlMeyer(m) + delta;
		double lo = m;
		double hi = 50;
		for (int i = 0; i < 200; i++) {
			double mid = 0.5 * (lo + hi);
			if (prandtlMeyer(mid) < target) {
				lo = mid;
			} else {
				hi = mid;
			}
		}
		double m2 = 0.5 * (lo + hi);
		double k = (GAMMA - 1) / 2;
		return Math.pow((1 + k * m * m) / (1 + k * m2 * m2), GAMMA / (GAMMA - 1));
	}

	/** Exact surface pressure coefficient for a deflection delta (positive compressive). */
	static double exactCp(double m, double delta) {
		double ratio = delta >= 0 ? shockPressureRatio(m, delta) : expansionPressureRatio(m, -delta);
		return (ratio - 1) / (0.5 * GAMMA * m * m);
	}

	@Test
	public void exactRelationsReproduceReport1135Tables() {
		// M 2, 10 deg: wave angle 39.31 deg, p2/p1 1.707 (Report 1135 chart 2 and the
		// oblique-shock tables derived from its equations)
		assertEquals(39.31, Math.toDegrees(waveAngle(2.0, Math.toRadians(10))), 0.01);
		assertEquals(1.7066, shockPressureRatio(2.0, Math.toRadians(10)), 5e-4);
		// Prandtl-Meyer angle, Report 1135 table II: nu(2) = 26.380 deg, nu(3) = 49.757 deg
		assertEquals(26.380, Math.toDegrees(prandtlMeyer(2.0)), 1e-3);
		assertEquals(49.757, Math.toDegrees(prandtlMeyer(3.0)), 1e-3);
	}

	@Test
	public void busemannCoefficientsAreTheExpansionOfTheExactPressure() {
		double delta = Math.toRadians(0.1);
		for (double m : new double[] { 1.3, 1.5, 2.0, 2.38, 3.0, 4.3 }) {
			double up = exactCp(m, delta);
			double down = exactCp(m, -delta);
			double c1 = (up - down) / (2 * delta);
			double c2 = (up + down) / (2 * delta * delta);
			assertEquals(FinSetCalc.busemannK1(m), c1, 1e-4 * c1, "C1 at M " + m);
			assertEquals(FinSetCalc.busemannK2(m), c2, 5e-3 * c2, "C2 at M " + m);
		}
	}

	/**
	 * Shock-expansion lift slope of the single wedge with faces at +-theta to the chord: the
	 * windward face turns the flow by theta + alpha, the leeward by theta - alpha, each acts
	 * on the chord projection, so c_n = Cp(theta + alpha) - Cp(theta - alpha). Second-order
	 * theory gives 4 / beta + 4 C2 theta. Over M 1.83-4.3 (the Basic Finner range shots) the
	 * second-order slope is 0.4-1.2 % below the exact one, the first-order 4 / beta 9-18 %.
	 */
	@Test
	public void wedgeSectionLiftSlopeMatchesShockExpansionTheory() {
		double theta = 0.04;
		double alpha = Math.toRadians(0.05);
		for (double m : new double[] { 1.83, 2.38, 2.72, 3.15, 3.73, 4.3 }) {
			double exact = ((exactCp(m, theta + alpha) - exactCp(m, theta - alpha))
					- (exactCp(m, theta - alpha) - exactCp(m, theta + alpha))) / (2 * alpha);
			double ackeret = 2 * FinSetCalc.busemannK1(m);
			double secondOrder = ackeret + 4 * FinSetCalc.busemannK2(m) * theta;
			assertEquals(exact, secondOrder, 0.015 * exact, "second order at M " + m);
			assertTrue(exact - ackeret > 0.09 * exact, "thickness lift at M " + m);
		}
	}

	/**
	 * FinSetCalc scales the Basic Finner panel's slope by exactly 1 + 2 C2 theta / C1, the
	 * ratio of second- to first-order section theory; the finite-panel ratio multiplies both.
	 */
	@Test
	public void finSetCalcAppliesTheSecondOrderRatio() {
		Rocket rocket = SupersonicTestRockets.makeBasicFinner();
		FinSet fins = null;
		for (RocketComponent c : rocket) {
			if (c instanceof FinSet) {
				fins = (FinSet) c;
			}
		}
		double theta = 0.04;
		try {
			for (double m : new double[] { 1.83, 2.38, 3.15, 4.3 }) {
				FlightConditions conditions = new FlightConditions(rocket.getSelectedConfiguration());
				conditions.setMach(m);
				conditions.setAOA(0);
				AblationConfig.secondOrderFinThicknessLift = true;
				double with = new FinSetCalc(fins).calculateFinCNa1(conditions);
				AblationConfig.secondOrderFinThicknessLift = false;
				double without = new FinSetCalc(fins).calculateFinCNa1(conditions);
				double ratio = 1 + 2 * FinSetCalc.busemannK2(m) * theta / FinSetCalc.busemannK1(m);
				assertEquals(ratio, with / without, 1e-9, "M " + m);
			}
		} finally {
			AblationConfig.reset();
		}
	}
}
