package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.ShockGeometry;

/**
 * Closed-form checks of {@link FinSetCalc#transonicLocalMachCorrection}: the local-Mach
 * correction at a fin station is faded in over M 1-1.3 with zero slope at M 1 (the transonic
 * "Mach number freeze", Bryson, NACA TN 2560 / Report 1094) instead of following
 * ShockGeometry's linear M 1.0-1.1 blend, and is unchanged from M 1.3 on.
 */
public class FinLocalMachTransonicFadeTest {

	/** Station Mach number as ShockGeometry reports it: freestream plus the blended correction. */
	private static double station(double mach, double unblended) {
		return mach + ShockGeometry.nearSonicBlend(mach) * (unblended - mach);
	}

	private static double smoothstep(double t) {
		double x = Math.min(Math.max(t, 0), 1);
		return x * x * (3 - 2 * x);
	}

	@Test
	void noCorrectionAtOrBelowSonic() {
		for (double m : new double[] { 0.3, 0.8, 0.99, 1.0 }) {
			assertEquals(0.0, FinSetCalc.transonicLocalMachCorrection(m, m), 0.0);
		}
	}

	@Test
	void unchangedFromTheEndOfTheTransonicBand() {
		for (double m : new double[] { 1.3, 1.5, 2.0, 4.0 }) {
			double s = station(m, m + 0.4);
			assertEquals(s - m, FinSetCalc.transonicLocalMachCorrection(m, s), 0.0);
		}
		// continuous at the band end
		double below = FinSetCalc.transonicLocalMachCorrection(1.3 - 1e-9, station(1.3 - 1e-9, 1.7));
		assertEquals(0.4, below, 1e-7);
	}

	/**
	 * Inside the band the near-sonic blend is divided out exactly and the smoothstep applied
	 * instead, so the correction is s((M - 1) / 0.3) times the unblended station correction.
	 */
	@Test
	void smoothstepReplacesTheLinearNearSonicBlend() {
		double raw = 2.4; // seed 5024119: station Mach 3.44 behind an ellipsoid reducer at M 1.001
		for (double m = 1.002; m < 1.3; m += 0.002) {
			double expected = smoothstep((m - 1) / 0.3) * raw;
			double got = FinSetCalc.transonicLocalMachCorrection(m, station(m, m + raw));
			assertEquals(expected, got, 1e-12 * raw, "M " + m);
		}
	}

	/**
	 * The rate at which the fin Mach number departs from freestream is bounded by the
	 * smoothstep's 1.5 / 0.3 = 5 per unit Mach times the correction, half of the 10 per unit
	 * Mach of the linear M 1.0-1.1 blend, and zero at M 1 itself.
	 */
	@Test
	void correctionGrowsWithZeroSlopeAtSonic() {
		double raw = 2.4, h = 1e-4;
		double maxSlope = 0;
		for (double m = 1.0; m < 1.35; m += h) {
			double a = FinSetCalc.transonicLocalMachCorrection(m, station(m, m + raw));
			double b = FinSetCalc.transonicLocalMachCorrection(m + h, station(m + h, m + h + raw));
			maxSlope = Math.max(maxSlope, (b - a) / h);
			assertTrue(b >= a - 1e-12, "monotone at M " + m);
		}
		assertTrue(maxSlope <= 5.0 * raw * 1.001, "max slope " + maxSlope);
		double nearSonic = FinSetCalc.transonicLocalMachCorrection(1.003, station(1.003, 1.003 + raw)) / 0.003;
		assertTrue(nearSonic < 0.2 * raw, "slope near M 1: " + nearSonic);
	}
}
