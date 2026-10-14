package info.openrocket.core.campaign;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.params.ParameterizedTest;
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
}
