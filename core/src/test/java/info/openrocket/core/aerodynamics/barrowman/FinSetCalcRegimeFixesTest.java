package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AblationConfig;
import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.BarrowmanDragCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.aerodynamics.ShockGeometry;
import info.openrocket.core.aerodynamics.SupersonicTestRockets;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.MathUtil;
import info.openrocket.core.util.Transformation;

/**
 * Focused regression tests for the fin-model fixes in {@link FinSetCalc},
 * {@link TransonicSimilarity} and {@link PittsNielsenKaattari}. Each test fails on the
 * code before the fix it names.
 */
public class FinSetCalcRegimeFixesTest extends BaseTestCase {

	private static final double BODY_RADIUS = 0.05;

	/** Rocket with one trapezoidal fin set on a 1 m body tube. */
	private static TrapezoidFinSet makeFins(int count, double rootChord, double tipChord, double sweepLength,
			double span, double thickness, FinSet.CrossSection section) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 0.4, BODY_RADIUS);
		stage.addChild(nose);
		BodyTube body = new BodyTube(1.0, BODY_RADIUS, 0.002);
		stage.addChild(body);
		TrapezoidFinSet fins = new TrapezoidFinSet(count, rootChord, tipChord, sweepLength, span);
		fins.setCrossSection(section);
		fins.setThickness(thickness);
		fins.setAxialMethod(AxialMethod.BOTTOM);
		fins.setAxialOffset(0.0);
		body.addChild(fins);
		rocket.enableEvents();
		return fins;
	}

	private static FlightConditions conditions(FinSet fins, double mach) {
		FlightConditions c = new FlightConditions(((Rocket) fins.getRoot()).getSelectedConfiguration());
		c.setMach(mach);
		c.setAOA(0.0);
		return c;
	}

	// ---- F8: Busemann coefficients in closed form ----

	@Test
	public void busemannCoefficientsAreClosedFormAboveTheOldTableEnd() {
		// Hand-computed from K1 = 2/beta, K2 = ((g+1)M^4 - 4 beta^2) / (2 beta^4),
		// K3 = C3 - D / 2, C3 = ((g+1)M^8 + (2g^2 - 7g - 5)M^6 + 10(g+1)M^4 - 12M^2 + 8) / (6 beta^7),
		// D = (g+1)M^4 ((5 - 3g)M^4 + (4g - 12)M^2 + 8) / (48 beta^7), g = 1.4, M = 8.
		// The old table stopped at M 4.9 and held K1 = 0.417 from there on.
		assertEquals(0.2519763153394848, FinSetCalc.busemannK1(8.0), 1e-12);
		assertEquals(1.2066515495086922, FinSetCalc.busemannK2(8.0), 1e-12);
		assertEquals(3.00166736522015, FinSetCalc.busemannK3(8.0), 1e-9);
	}

	@Test
	public void unsweptFinCNaKeepsFallingWithMachPastTheOldTable() {
		// Rectangular unswept fin, alpha = 0: CNa = A K1 / Aref, so CNa(8)/CNa(6) = K1(8)/K1(6)
		// = sqrt(35/63). The constant-extrapolated table gave exactly 1.
		// With the finite-panel lift each slope also carries Bonney's tip relief of the rectangular
		// panel pair (aspect ratio 2), 1 - 1 / (2 beta A).
		TrapezoidFinSet fins = makeFins(4, 0.1, 0.1, 0.0, 0.1, 0.002, FinSet.CrossSection.SQUARE);
		try {
			for (boolean finitePanel : new boolean[] { false, true }) {
				AblationConfig.finitePanelSupersonicLift = finitePanel;
				FinSetCalc calc = new FinSetCalc(fins);
				double cna6 = calc.calculateFinCNa1(conditions(fins, 6.0));
				double cna8 = calc.calculateFinCNa1(conditions(fins, 8.0));
				double tip = finitePanel
						? (1 - 1 / (4 * Math.sqrt(63.0))) / (1 - 1 / (4 * Math.sqrt(35.0)))
						: 1;
				assertEquals(Math.sqrt(35.0 / 63.0) * tip, cna8 / cna6, finitePanel ? 1e-4 : 1e-9);
			}
		} finally {
			AblationConfig.reset();
		}
	}

	// ---- F9: subsonic-leading-edge delta-wing theory replaces the fitted K1 floor ----

	@Test
	public void ellipticIntegralMatchesKnownValues() {
		assertEquals(Math.PI / 2, FinSetCalc.ellipticE(0.0), 1e-14);
		assertEquals(1.0, FinSetCalc.ellipticE(1.0), 1e-12);
		// E(sin 60 deg), by direct quadrature
		assertEquals(1.2110560275684246, FinSetCalc.ellipticE(Math.sqrt(0.75)), 1e-12);
	}

	@Test
	public void subsonicLeadingEdgeRatioIsPucketStewart() {
		// m = 0.5: pi m / (2 E(sqrt(1 - m^2)))
		assertEquals(0.6485233924101611, FinSetCalc.leadingEdgeLiftRatio(0.5), 1e-12);
		assertEquals(1.0, FinSetCalc.leadingEdgeLiftRatio(1.1), 0.0);
		assertEquals(1.0, FinSetCalc.leadingEdgeLiftRatio(3.0), 0.0);
	}

	@Test
	public void leadingEdgeRatioIsC1AcrossTheSonicLeadingEdgeBridge() {
		double h = 1e-6;
		for (double m : new double[] { 0.9, 1.1 }) {
			double below = FinSetCalc.leadingEdgeLiftRatio(m - h);
			double at = FinSetCalc.leadingEdgeLiftRatio(m);
			double above = FinSetCalc.leadingEdgeLiftRatio(m + h);
			assertEquals(below, at, 1e-5, "value continuous at m=" + m);
			assertEquals(at, above, 1e-5, "value continuous at m=" + m);
			double slopeBelow = (at - FinSetCalc.leadingEdgeLiftRatio(m - 1e-3)) / 1e-3;
			double slopeAbove = (FinSetCalc.leadingEdgeLiftRatio(m + 1e-3) - at) / 1e-3;
			assertEquals(slopeBelow, slopeAbove, 2e-2, "slope continuous at m=" + m);
		}
	}

	@Test
	public void highlySweptFinNeverExceedsAckeretAtHighMach() {
		// 70 deg delta fin, AR < 1.8. At M 5.82 its leading edge is supersonic
		// (beta cot 70 = 2.1), so linear theory gives the Ackeret panel lift slope
		// 4/beta = 2 K1 (both faces, K1 = 2/beta each). The fitted floor held K1 at 0.50,
		// 44% above Ackeret.
		double span = 0.05;
		TrapezoidFinSet fins = makeFins(4, 0.137, 0.0, span * Math.tan(Math.toRadians(70)), span,
				0.002, FinSet.CrossSection.SQUARE);
		// A delta wing with supersonic leading edges has exactly the Ackeret slope in linear
		// theory (Puckett &amp; Stewart), which the finite-panel table holds to its interpolation
		// accuracy.
		double mach = 5.82;
		try {
			for (boolean finitePanel : new boolean[] { false, true }) {
				AblationConfig.finitePanelSupersonicLift = finitePanel;
				FinSetCalc calc = new FinSetCalc(fins);
				FlightConditions c = conditions(fins, mach);
				double slope = calc.calculateFinCNa1(c) * c.getRefArea() / calc.finArea;
				double ackeret = 4.0 / Math.sqrt(mach * mach - 1);
				assertEquals(ackeret, slope, finitePanel ? 3e-3 * ackeret : 1e-9);
			}
		} finally {
			AblationConfig.reset();
		}
	}

	// ---- F2: no transonic-similarity override below M 0.9 ----

	@Test
	public void thickFinCNaIsBarrowmanBelowMach09() {
		// t/c = 0.10 puts K_trans above -2 from M 0.76, and the override used to cut CNa
		// by ~18% at M 0.85. Expected: Barrowman's subsonic formula.
		double chord = 0.1;
		TrapezoidFinSet fins = makeFins(4, chord, chord, 0.0, 0.1, 0.1 * chord, FinSet.CrossSection.SQUARE);
		FinSetCalc calc = new FinSetCalc(fins);
		double mach = 0.85;
		FlightConditions c = conditions(fins, mach);
		double s = calc.span;
		double expected = 2 * Math.PI * s * s
				/ (1 + Math.sqrt(1 + (1 - mach * mach) * MathUtil.pow2(s * s / (calc.finArea * calc.cosGamma))))
				/ c.getRefArea();
		assertEquals(expected, calc.calculateFinCNa1(c), 1e-12);
	}

	// ---- F3 / F4: per-instance trailing-edge base drag ----

	@Test
	public void squareFinBaseDragIsPerInstanceAndUpstreamValued() {
		double baseCD = 0.3;
		for (int count : new int[] { 3, 6 }) {
			TrapezoidFinSet fins = makeFins(count, 0.1, 0.05, 0.03, 0.08, 0.004, FinSet.CrossSection.SQUARE);
			FinSetCalc calc = new FinSetCalc(fins);
			for (double mach : new double[] { 0.3, 2.0 }) {
				FlightConditions c = conditions(fins, mach);
				double expected = baseCD * 0.08 * 0.004 / c.getRefArea();
				assertEquals(expected, calc.calculateComponentBaseCD(c, baseCD, new WarningSet()), 1e-15,
						count + " fins, M=" + mach);
			}
		}
	}

	@Test
	public void roundedFinBaseDragIsHalfTheSquareValue() {
		double baseCD = 0.3;
		TrapezoidFinSet fins = makeFins(4, 0.1, 0.05, 0.03, 0.08, 0.004, FinSet.CrossSection.ROUNDED);
		FinSetCalc calc = new FinSetCalc(fins);
		FlightConditions c = conditions(fins, 0.5);
		double expected = baseCD * 0.08 * 0.004 / 2 / c.getRefArea();
		assertEquals(expected, calc.calculateComponentBaseCD(c, baseCD, new WarningSet()), 1e-15);
	}

	@Test
	public void explicitTrailingEdgeThicknessOverridesTheCrossSectionDefault() {
		double baseCD = 0.3;
		TrapezoidFinSet fins = makeFins(4, 0.1, 0.05, 0.03, 0.08, 0.004, FinSet.CrossSection.AIRFOIL);
		fins.setTrailingEdgeThickness(0.001);
		FinSetCalc calc = new FinSetCalc(fins);
		FlightConditions c = conditions(fins, 0.5);
		double expected = baseCD * 0.08 * 0.001 / c.getRefArea();
		assertEquals(expected, calc.calculateComponentBaseCD(c, baseCD, new WarningSet()), 1e-15);
	}

	// ---- F5: per-instance fin-body junction drag ----

	@Test
	public void junctionDragIsPerInstance() {
		double cf = 0.004;
		// t/c = 12% at the root: Hoerner's junction drag is positive there.
		double thickness = 0.012;
		for (int count : new int[] { 3, 6 }) {
			TrapezoidFinSet fins = makeFins(count, 0.1, 0.05, 0.03, 0.08, thickness, FinSet.CrossSection.SQUARE);
			FinSetCalc calc = new FinSetCalc(fins);
			FlightConditions c = conditions(fins, 0.5);
			double sRef = c.getRefArea();
			double rootChord = calc.rootChord;
			double tc = thickness / rootChord;
			double expected = cf * (1 + 2 * thickness / calc.getMACLength()) * 2 * calc.finArea / sRef
					+ (0.75 * tc - 0.0003 / (tc * tc)) * thickness * thickness / sRef;
			assertEquals(expected, calc.calculateFrictionCD(c, cf, new WarningSet()), 1e-15, count + " fins");
		}
	}

	/** Hoerner (1965) Eq. 8-12 junction drag: zero below t/c ~ 7.4% (floored), positive above. */
	@Test
	public void junctionDragFollowsHoernerEquation12() {
		assertEquals(0.0, FinSetCalc.junctionDragArea(0.003, 0.15), 0.0); // t/c 2%: Eq. 12 negative, floored
		double tcZero = Math.cbrt(0.0003 / 0.75);
		assertEquals(0.0737, tcZero, 1e-4);
		assertEquals(0.0, FinSetCalc.junctionDragArea(0.999 * tcZero, 1.0), 1e-12);
		double t = 0.01, c = 0.1;
		assertEquals((0.75 * 0.1 - 0.0003 / 0.01) * t * t, FinSetCalc.junctionDragArea(t, c), 1e-15);
		assertEquals(0.0, FinSetCalc.junctionDragArea(0.0, c), 0.0);
	}

	// ---- F10: swept wave drag and bevel-dependent section factor ----

	@Test
	public void sweptWaveDragFactorFollowsDatcomAndJones() {
		// m = beta cot(Lambda); tan(Lambda) = 1 gives m = beta.
		double cos45 = Math.cos(Math.toRadians(45));
		assertEquals(0.5, FinSetCalc.sweptWaveDragFactor(0.5, cos45), 1e-12);        // subsonic LE: g = m
		assertEquals(3 / Math.sqrt(8), FinSetCalc.sweptWaveDragFactor(3.0, cos45), 1e-12); // Jones: m/sqrt(m^2-1)
		assertEquals(1.0, FinSetCalc.sweptWaveDragFactor(2.0, 1.0), 0.0);              // unswept: Ackeret
	}

	@Test
	public void sweptWaveDragFactorIsC1AcrossTheSonicLeadingEdge() {
		double cos45 = Math.cos(Math.toRadians(45));
		for (double m : new double[] { 1.0, 1.5 }) {
			double d = 1e-4;
			double at = FinSetCalc.sweptWaveDragFactor(m, cos45);
			assertEquals(FinSetCalc.sweptWaveDragFactor(m - 1e-9, cos45), at, 1e-6);
			assertEquals(FinSetCalc.sweptWaveDragFactor(m + 1e-9, cos45), at, 1e-6);
			double slopeBelow = (at - FinSetCalc.sweptWaveDragFactor(m - d, cos45)) / d;
			double slopeAbove = (FinSetCalc.sweptWaveDragFactor(m + d, cos45) - at) / d;
			assertEquals(slopeBelow, slopeAbove, 1e-2, "slope continuous at m=" + m);
		}
	}

	@Test
	public void knownBevelSetsTheHexagonalSectionFactor() {
		// Unswept rectangular fin, chord c = 0.1 m, t = 2 mm. With a 30 mm bevel at both edges
		// (a 1.9 deg wedge, so sharp and attached) K = c (1/x1 + 1/x3) = 6.67, against
		// K = 4 for an unspecified (pure double-wedge) section. A rectangular wing has the two-dimensional
		// drag (ARC C.P. 313, Section 3.13), so the area rule keeps the ratio, to its quadrature accuracy.
		double chord = 0.1;
		double x1 = 0.03;
		TrapezoidFinSet unknown = makeFins(4, chord, chord, 0.0, 0.1, 0.002, FinSet.CrossSection.HEXAGONAL);
		TrapezoidFinSet bevelled = makeFins(4, chord, chord, 0.0, 0.1, 0.002, FinSet.CrossSection.HEXAGONAL);
		bevelled.setLeadingEdgeBevelLength(x1);
		double cdUnknown = new FinSetCalc(unknown).waveDragPlanformCD(3.0);
		double cdBevelled = new FinSetCalc(bevelled).waveDragPlanformCD(3.0);
		assertEquals((chord / x1 + chord / x1) / 4.0, cdBevelled / cdUnknown, 2e-3);
	}

	// ---- F11: roll damping is continuous at the transonic interpolation endpoints ----

	@Test
	public void rollDampingIsContinuousAtMach09And15() {
		TrapezoidFinSet fins = makeFins(4, 0.1, 0.05, 0.03, 0.08, 0.003, FinSet.CrossSection.SQUARE);
		FinSetCalc calc = new FinSetCalc(fins);
		for (double edge : new double[] { 0.9, 1.5 }) {
			double below = rollDamping(calc, fins, edge - 1e-7);
			double above = rollDamping(calc, fins, edge + 1e-7);
			assertTrue(Math.abs(below) > 0, "sanity: damping must be non-zero");
			assertEquals(below, above, 1e-5 * Math.abs(below), "roll damping step at M=" + edge);
		}
	}

	private static double rollDamping(FinSetCalc calc, FinSet fins, double mach) {
		FlightConditions c = conditions(fins, mach);
		c.setRollRate(5.0);
		AerodynamicForces f = new AerodynamicForces();
		calc.calculateNonaxialForces(c, Transformation.IDENTITY, f, new WarningSet());
		return f.getCrollDamp();
	}

	// ---- F12: SBLI chord reduction has no onset step ----

	@Test
	public void sbliOnsetIsContinuous() {
		// A 20% thick fin separates the body boundary layer from M 1.2 to about M 1.55. The
		// reduction used to switch on in full at M 1.2. Test continuity by refinement: across
		// a jump the largest sampled step does not shrink when the sampling is refined.
		TrapezoidFinSet fins = makeFins(4, 0.1, 0.1, 0.0, 0.1, 0.02, FinSet.CrossSection.SQUARE);
		FinSetCalc calc = new FinSetCalc(fins);
		double coarse = maxCNaStep(calc, fins, 0.02);
		double fine = maxCNaStep(calc, fins, 0.005);
		assertTrue(coarse > 0 && fine > 0, "sanity");
		assertTrue(coarse / fine > 3.0, "max step shrank only " + coarse / fine + "x on 4x refinement");
	}

	private static double maxCNaStep(FinSetCalc calc, FinSet fins, double dMach) {
		double worst = 0;
		double prev = finCNa(calc, fins, 1.1);
		for (double mach = 1.1 + dMach; mach <= 1.7 + 1e-9; mach += dMach) {
			double cna = finCNa(calc, fins, mach);
			worst = Math.max(worst, Math.abs(cna - prev));
			prev = cna;
		}
		return worst;
	}

	private static double finCNa(FinSetCalc calc, FinSet fins, double mach) {
		FlightConditions c = conditions(fins, mach);
		c.setTheta(Math.PI / 2);
		AerodynamicForces f = new AerodynamicForces();
		calc.calculateNonaxialForces(c, Transformation.IDENTITY, f, new WarningSet());
		return f.getCP().getWeight();
	}

	// ---- F6: local Mach applied; the body-surface dynamic pressure ratio is not ----

	@Test
	public void localFlowAppliesLocalMachOnly() {
		Rocket rocket = SupersonicTestRockets.makeConeCylinderFins();
		FlightConfiguration config = rocket.getSelectedConfiguration();
		FinSet fins = null;
		for (RocketComponent c : rocket) {
			if (c instanceof FinSet) {
				fins = (FinSet) c;
			}
		}
		// Just behind the nose shoulder, where the flow is still over-expanded; far aft it
		// has recompressed to free stream (S1) and there is no local correction to test.
		fins.setAxialMethod(AxialMethod.TOP);
		fins.setAxialOffset(0.0);
		FinSetCalc calc = new FinSetCalc(fins);
		double mach = 2.5;
		FlightConditions c = new FlightConditions(config);
		c.setMach(mach);
		c.setTheta(Math.PI / 2);
		ShockGeometry sg = ShockGeometry.compute(config, c);
		calc.setShockGeometry(sg);
		ShockGeometry.LocalConditions local = calc.getLocalConditions(sg);
		assertTrue(local != null, "sanity: supersonic shock geometry");

		AerodynamicForces withLocal = new AerodynamicForces();
		calc.calculateNonaxialForces(c, Transformation.IDENTITY, withLocal, new WarningSet());

		// The fin sees the body flow averaged over its planform (FinSetCalc.planformStationMach)
		double stationMach = calc.planformStationMach(mach);
		double x = Math.min(Math.abs(stationMach - mach) / 0.10, 1.0);
		double w = x * x * (3 - 2 * x);
		double effectiveMach = mach + w * (stationMach - mach);
		double qRatio = 1 + w * (local.dynamicPressureRatio - 1);

		calc.setShockGeometry(null);
		FlightConditions atLocal = new FlightConditions(config);
		atLocal.setMach(effectiveMach);
		atLocal.setTheta(Math.PI / 2);
		AerodynamicForces freestream = new AerodynamicForces();
		calc.calculateNonaxialForces(atLocal, Transformation.IDENTITY, freestream, new WarningSet());

		// The surface q ratio describes the stream tube next to the body, not the fin span,
		// so it must not scale the fin lift.
		assertTrue(Math.abs(qRatio - 1) > 1e-3, "test premise: dynamic pressure ratio differs from 1");
		assertEquals(freestream.getCP().getWeight(), withLocal.getCP().getWeight(),
				1e-9 * withLocal.getCP().getWeight());
	}

	// ---- F7: NACA Report 1307 slender-body interference (reference only, not applied) ----

	@Test
	public void slenderBodyInterferenceFactorsMatchReport1307() {
		// Hand-computed from the Report 1307 slender-body expressions at r/s_m = 0.5.
		assertEquals(1.4502751208182116, PittsNielsenKaattari.kWBSlenderBody(0.5), 1e-12);
		assertEquals(0.7997248791817884, PittsNielsenKaattari.kBWSlenderBody(0.5), 1e-12);
		assertEquals(1.0, PittsNielsenKaattari.kWBSlenderBody(0.0), 0.0);
	}

	// ---- F14: theta_max table reproduces the shock solver ----

	@Test
	public void thetaMaxTableReproducesTheShockSolver() {
		for (double mach : new double[] { 1.005, 1.1, 1.37, 2.0, 3.333, 5.0, 9.99, 19.5 }) {
			double exact = info.openrocket.core.aerodynamics.shocks.ObliqueShockSolver.maxDeflectionAngle(mach);
			assertEquals(exact, FinSetCalc.ThetaMaxTable.get(mach), 2e-4, "theta_max at M=" + mach);
		}
	}
}
