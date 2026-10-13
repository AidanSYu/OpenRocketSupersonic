package info.openrocket.core.models.atmosphere;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * {@link AtmosphericConditions#effectiveGamma} must be C1 continuous: the former
 * hard onset at 800 K stepped gamma from 1.400 to 1.354.
 */
public class EffectiveGammaContinuityTest {

	private static double gamma(double t) {
		return AtmosphericConditions.effectiveGamma(t);
	}

	private static double slope(double t, double h) {
		return (gamma(t + h) - gamma(t - h)) / (2 * h);
	}

	@Test
	void noJumpAtFormerThreshold() {
		assertEquals(gamma(800.0 - 1e-6), gamma(800.0 + 1e-6), 1e-8);
	}

	@Test
	void valueAndSlopeContinuousEverywhere() {
		double h = 1e-3;
		for (double t = 200; t <= 8000; t += 0.5) {
			double left = (gamma(t) - gamma(t - h)) / h;
			double right = (gamma(t + h) - gamma(t)) / h;
			assertEquals(gamma(t - h), gamma(t + h), 1e-5, "jump at T=" + t);
			// one-sided slopes agree to the finite-difference truncation error
			assertEquals(left, right, 2e-6 + 1e-3 * Math.abs(left), "slope kink at T=" + t);
		}
	}

	@Test
	void slopeContinuousAtBlendEdges() {
		// ambient onset, end of the phase-in, and the rounded 1.3 floor
		for (double t : new double[] { 300.0, 600.0 }) {
			assertEquals(slope(t - 0.01, 0.005), slope(t + 0.01, 0.005), 1e-7, "slope at T=" + t);
		}
		assertEquals(1.4, gamma(300.0), 0);
		assertEquals(0.0, slope(300.0 + 1e-4, 1e-5), 1e-8);
	}

	@Test
	void physicalValues() {
		// Einstein-oscillator air vs tabulated equilibrium air (1.387 @ 500 K, 1.354 @ 1000 K)
		assertEquals(1.39, gamma(500), 0.005);
		assertEquals(1.35, gamma(800), 0.01);
		double prev = gamma(250);
		for (double t = 250; t <= 8000; t += 10) {
			double g = gamma(t);
			assertTrue(g <= prev + 1e-15, "non-increasing at T=" + t);
			assertTrue(g >= 1.3 && g <= 1.4, "range at T=" + t);
			prev = g;
		}
	}
}
