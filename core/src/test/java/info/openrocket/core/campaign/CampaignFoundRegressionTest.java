package info.openrocket.core.campaign;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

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
}
