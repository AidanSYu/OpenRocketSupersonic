package info.openrocket.core.campaign;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

import info.openrocket.core.masscalc.MassCalculator;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.SymmetricComponent;

/**
 * Defects found by the aero fuzz campaign ({@link AeroFuzzCampaignTest}), pinned on the random
 * rockets that exposed them. Runs in the default tier: no ORP_CAMPAIGN needed.
 */
public class CampaignFoundRegressionTest {

	@BeforeAll
	static void setup() {
		Campaign.installInjector();
	}

	/**
	 * Fuzz round 1: about 3 % of rockets with an ogive or parabolic nose threw an AssertionError at
	 * the first evaluation. SymmetricComponentCalc.isConicalNose sampled x = length * i / n, which
	 * at i == n can round one ulp past the length and trip Transition.Shape.getRadius's
	 * x <= length assertion. The throw then left the calculators' component maps half-built, so
	 * every later evaluation of the rocket failed with a NullPointerException.
	 */
	@ParameterizedTest
	@ValueSource(longs = { 1000013, 1000016, 1000039 })
	void noseFullnessSamplingStaysInsideTheNose(long seed) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		AeroProbe probe = new AeroProbe(b.rocket.getSelectedConfiguration());
		for (double mach : new double[] { 0.01, 0.012, 0.5, 2.0 }) {
			AeroProbe.Sample s = probe.eval(mach, 0, 0);
			assertFalse(s.threw, () -> "seed " + seed + " M " + mach + ": " + s.error);
			assertTrue(s.finite(), () -> "seed " + seed + " M " + mach + ": " + s);
		}
	}

	/**
	 * Fuzz round 1: tube-fin rockets' xCP and Cmq stepped at exactly M 0.5 and M 2. Upstream's
	 * TubeFinSetCalc never computed its CP interpolation polynomial, so between those Mach numbers
	 * the tube CP sat at the leading edge.
	 */
	@ParameterizedTest
	@ValueSource(longs = { 1004814, 1001116 })
	void tubeFinCPIsContinuousAcrossTheBlendWindow(long seed) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		AeroProbe probe = new AeroProbe(b.rocket.getSelectedConfiguration());
		for (double edge : new double[] { 0.5, 2.0 }) {
			AeroProbe.Sample lo = probe.eval(edge - 0.002, 0, 0), hi = probe.eval(edge + 0.002, 0, 0);
			double step = Math.abs(hi.xcp - lo.xcp) / b.length;
			assertTrue(step < 0.003, () -> "seed " + seed + " xCP step " + step + " L across M " + edge);
		}
	}

	/** Relative CNa change between two Mach numbers (the fuzz flags more than 3 % per 0.002). */
	private static double cnaStep(long seed, double machA, double machB) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		AeroProbe probe = new AeroProbe(b.rocket.getSelectedConfiguration());
		AeroProbe.Sample a = probe.eval(machA, 0, 0), c = probe.eval(machB, 0, 0);
		return Math.abs(c.cna - a.cna) / Math.max(Math.abs(a.cna), Math.abs(c.cna));
	}

	/**
	 * Fuzz round 2: fins behind a shaped nose (ellipsoid, Haack, power) stepped in CNa by 50-180 %
	 * at the Mach number where the equivalent-cone tip shock attaches (M 1.19 for an L/D 2
	 * ellipsoid). ShockGeometry let the subsonic flow behind a detached tip shock run along the
	 * whole nose without expanding, while just above detachment the same nose expanded it by the
	 * full tip angle, so the local Mach at the fins jumped from about 1.0 to 1.5.
	 */
	@ParameterizedTest
	@CsvSource({ "1000256, 1.192, 1.194", "1000827, 1.266, 1.268", "1001090, 1.506, 1.508" })
	void shapedNoseReExpandsBehindADetachedTipShock(long seed, double machA, double machB) {
		double step = cnaStep(seed, machA, machB);
		assertTrue(step < 0.01, () -> "seed " + seed + " CNa step " + step + " across M " + machA + "-" + machB);
	}

	/**
	 * Fuzz round 2: fins behind a reducer or flare stepped in CNa by 10-20 % where the
	 * compression onto the next tube passed the maximum deflection angle: ShockGeometry switched
	 * from the weak oblique shock (M2 about 0.97) straight to a normal shock (M2 0.48 at M 2.9).
	 */
	@ParameterizedTest
	@CsvSource({ "1000057, 1.588, 1.590", "1000198, 1.296, 1.298", "1000621, 1.158, 1.160" })
	void compressionShockIsContinuousThroughDetachment(long seed, double machA, double machB) {
		double step = cnaStep(seed, machA, machB);
		assertTrue(step < 0.015, () -> "seed " + seed + " CNa step " + step + " across M " + machA + "-" + machB);
	}

	/**
	 * Fuzz round 2: at M 4-10, fins behind an ellipsoid, Haack, power or parabolic reducer (whose
	 * aft end is vertical) halved or doubled their CNa in one Mach step. ShockGeometry followed
	 * the vertical face by Prandtl-Meyer past the vacuum limit (M ~ 1e5, or a skipped turn one
	 * step later) and recompressed through a 90 deg normal shock, leaving a local Mach of 0 or
	 * about 3. The stream now separates at the Chapman-Korst turning angle.
	 */
	@ParameterizedTest
	@CsvSource({ "1001631, 7.714, 7.716", "1001969, 8.860, 8.862", "1001701, 4.084, 4.086" })
	void streamSeparatesFromASteepAftFacingSurface(long seed, double machA, double machB) {
		double step = cnaStep(seed, machA, machB);
		assertTrue(step < 0.01, () -> "seed " + seed + " CNa step " + step + " across M " + machA + "-" + machB);
	}

	/**
	 * Fuzz round 2: an ogive transition between equal radii (seed 1000704, OGIVE interstage
	 * 0.1428 -> 0.1428 m) had a longitudinal inertia of -1.12 and the mass calculation threw
	 * BugException "negative inertia value". SymmetricComponent took each slice's inertia as
	 * the difference of two enclosing cones of height ~ 1 / (r2 - r1), which cancels
	 * catastrophically for a near-cylindrical slice.
	 */
	@Test
	void nearCylindricalTransitionHasPositiveInertia() {
		RandomRocketFactory.Built b = RandomRocketFactory.build(1000704);
		for (RocketComponent c : b.rocket) {
			if (c instanceof SymmetricComponent) {
				assertTrue(c.getLongitudinalUnitInertia() >= 0, () -> c + " Ilong " + c.getLongitudinalUnitInertia());
				assertTrue(c.getRotationalUnitInertia() >= 0, () -> c + " Irot " + c.getRotationalUnitInertia());
			}
		}
		assertDoesNotThrow(() -> MassCalculator.calculateLaunch(b.rocket.getSelectedConfiguration()));
	}

	/**
	 * Fuzz round 2: behind the vertical end of an ellipsoid shoulder the shock-expansion march
	 * expanded a M 6 stream past the Prandtl-Meyer vacuum limit (M -> Infinity, p = 0); the
	 * stations behind it went Infinity/NaN and the aft fin set took a NaN CNa, so the rocket's
	 * CNa, xCP and Croll were NaN at 14 Mach numbers between 6.06 and 9.32 (seed 1001202).
	 */
	@ParameterizedTest
	@ValueSource(doubles = { 6.062, 6.5, 7.3, 8.0, 9.324 })
	void steepShoulderLeavesFinCNaFinite(double mach) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(1001202);
		AeroProbe probe = new AeroProbe(b.rocket.getSelectedConfiguration());
		for (int k = -5; k <= 5; k++) {
			AeroProbe.Sample s = probe.eval(mach + 0.002 * k, 0, 0);
			assertTrue(s.finite() && Double.isFinite(s.xcp) && !s.clamped, () -> "seed 1001202: " + s);
		}
	}

	/**
	 * Fuzz round 2: the output sanitizer clamped CN at a fixed 100 (and Cm at 5000, CD at 10
	 * near alpha 0), flagging 457 of 2000 random rockets with FORCE_COEFFICIENT_CLAMPED. The
	 * raw values were physical: broadside crossflow of a fineness-64 airframe (1000000,
	 * 1000049), tube fins six body radii across (1000143), a pod-and-booster cluster on a
	 * 14 mm core (1001683). The ceilings now scale with the rocket's planform and frontal area.
	 */
	@ParameterizedTest
	@CsvSource({ "1000000, 2.0, 90", "1000049, 0.3, 90", "1000049, 2.0, 90", "1000143, 0.05, 14",
			"1000143, 1.2, 90", "1001683, 1.038, 0" })
	void physicalBroadsideCoefficientsAreNotClamped(long seed, double mach, double aoaDeg) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		AeroProbe.Sample s = new AeroProbe(b.rocket.getSelectedConfiguration()).eval(mach, Math.toRadians(aoaDeg), 0);
		assertTrue(s.finite(), () -> "seed " + seed + ": " + s);
		assertFalse(s.clamped, () -> "seed " + seed + ": " + s);
	}

	/**
	 * Fuzz round 2: Barrowman's supersonic fin CP (A beta - 0.67) / (2 A beta - 1) is singular
	 * at A beta = 0.5, and reached the M 0.5-2 polynomial through f(2). Low-aspect-ratio fins
	 * put the rocket CP up to ten rocket lengths ahead of the nose (seed 1000764: xCP = -105 m
	 * on a 10.6 m rocket at M 1.2; seed 1000060: -5.9 m on 1.06 m at M 1.5), which only the
	 * sanitizer's old fixed Cm clamp flagged.
	 */
	@ParameterizedTest
	@ValueSource(longs = { 1000060, 1000764 })
	void lowAspectRatioFinCPStaysOnTheRocket(long seed) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		AeroProbe probe = new AeroProbe(b.rocket.getSelectedConfiguration());
		for (double mach : new double[] { 1.038, 1.2, 1.5, 2.0, 3.0 }) {
			for (double aDeg : new double[] { 1, 14, 20 }) {
				AeroProbe.Sample s = probe.eval(mach, Math.toRadians(aDeg), 0);
				assertTrue(s.xcp > -0.25 * b.length && s.xcp < 1.25 * b.length,
						() -> "seed " + seed + " L " + b.length + ": " + s);
			}
		}
	}

	/**
	 * Fuzz round 2: reversed (base-first) flight. At alpha = 180 deg the flow is axial again, so
	 * no component may carry a normal force; fins used to keep their stall-plateau CN all the
	 * way to 180 deg.
	 */
	@ParameterizedTest
	@ValueSource(longs = { 1000000, 1000049, 1000143, 1001202 })
	void noNormalForceInAxialReversedFlow(long seed) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		AeroProbe probe = new AeroProbe(b.rocket.getSelectedConfiguration());
		for (double mach : new double[] { 0.3, 2.0 }) {
			AeroProbe.Sample s = probe.eval(mach, Math.PI, 0);
			assertTrue(s.finite() && !s.clamped && s.cd > 0, () -> "seed " + seed + ": " + s);
			assertTrue(Math.abs(s.cn) < 1e-9, () -> "seed " + seed + " CN at 180 deg: " + s);
		}
	}
}
