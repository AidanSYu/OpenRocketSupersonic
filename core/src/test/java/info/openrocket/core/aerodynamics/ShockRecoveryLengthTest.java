package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

/**
 * Recovery length behind a shoulder from the second-order shock-expansion method,
 * NACA TN 3527 / TR 1328 eq. (4) and (8), checked against a hand-computed value.
 */
public class ShockRecoveryLengthTest {

	private static final double G = 1.4;

	private static double omega(double m) {
		return Math.pow((1 + (G - 1) / 2 * m * m) / ((G + 1) / 2), (G + 1) / (2 * (G - 1))) / m;
	}

	@Test
	public void recoveryLengthUsesTheOmegaRatio() {
		// M1 = 1.8, p1 = 1.2 p_inf, 5 deg Prandtl-Meyer expansion onto a cylinder of radius 0.05 m:
		// M2 = 1.976327, p2 = 0.914238 p_inf.
		double m1 = 1.8;
		double delta = Math.toRadians(5);
		double m2 = 1.976327492331517;
		double p2 = 0.9142378474767728;
		double r = 0.05;
		double b2 = G * p2 * m2 * m2 / (2 * (m2 * m2 - 1));
		double dpds = b2 / r * (omega(m1) / omega(m2)) * Math.sin(delta);
		double expected = (1 - p2) / dpds;
		// 0.658 calibers; without the 1/Omega_2 factor it was 0.397.
		assertEquals(0.6577, expected / (2 * r), 1e-3);
		assertEquals(expected, ShockGeometry.recoveryLength(m1, delta, m2, p2, r), 1e-12);
	}
}
