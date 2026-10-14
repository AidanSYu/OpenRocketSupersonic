package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.shocks.NormalShockRelations;
import info.openrocket.core.aerodynamics.shocks.ObliqueShockSolver;

/**
 * Closures of the shock-expansion march beyond attached-flow theory: the compression shock
 * through detachment ({@link ShockGeometry#compressionShock}) and the Chapman-Korst separation
 * turn on aft-facing surfaces ({@link ShockGeometry#separationTurnAngle}).
 */
public class ShockGeometryClosureTest {

	private static final double GAMMA = 1.4;

	/** The wall state is continuous through detachment and reaches the normal shock at 90 deg. */
	@Test
	void compressionShockIsContinuousThroughDetachment() {
		for (double m : new double[] { 1.05, 1.2, 1.6, 2.9, 5.0 }) {
			double thetaMax = ObliqueShockSolver.maxDeflectionAngle(m, GAMMA);
			// The weak solution approaches theta_max like a square root, so compare at +-1e-10
			var below = ShockGeometry.compressionShock(m, thetaMax * (1 - 1e-10));
			var above = ShockGeometry.compressionShock(m, thetaMax * (1 + 1e-10));
			assertEquals(below.pressureRatio, above.pressureRatio, 1e-4 * below.pressureRatio, "p at M " + m);
			assertEquals(below.m2, above.m2, 1e-3, "M2 at M " + m);
			assertEquals(below.totalPressureRatio, above.totalPressureRatio, 1e-4, "p0 at M " + m);

			var step = ShockGeometry.compressionShock(m, Math.PI / 2);
			assertEquals(NormalShockRelations.pressureRatio(m, GAMMA), step.pressureRatio, 1e-9 * step.pressureRatio);
			assertEquals(NormalShockRelations.downstreamMach(m, GAMMA), step.m2, 1e-9);

			// monotone: a larger detached compression never lowers the wall pressure
			double prev = 0;
			for (double th = thetaMax; th <= Math.PI / 2; th += 0.01) {
				double p = ShockGeometry.compressionShock(m, th).pressureRatio;
				assertTrue(p >= prev - 1e-12, "pressure not monotone at M " + m + " theta " + th);
				prev = p;
			}
		}
	}

	/**
	 * Zero-boundary-layer Chapman-Korst turning angle: the turn by which the stream expands to the
	 * dead-air pressure behind a rearward-facing step.
	 */
	@Test
	void separationTurnAngleFollowsKorstTheory() {
		assertEquals(5.0, Math.toDegrees(ShockGeometry.separationTurnAngle(1.0)), 0.1);
		assertEquals(12.4, Math.toDegrees(ShockGeometry.separationTurnAngle(2.5)), 0.1);
		assertEquals(5.4, Math.toDegrees(ShockGeometry.separationTurnAngle(10.0)), 0.1);
		double prev = ShockGeometry.separationTurnAngle(1.0);
		for (double m = 1.01; m < 25; m += 0.01) {
			double t = ShockGeometry.separationTurnAngle(m);
			// at most 0.2 deg per 0.01 in Mach (the steepest part is near M 1, about 0.16 deg)
			assertTrue(t > 0 && Math.abs(t - prev) < Math.toRadians(0.2), "turn not smooth at M " + m);
			prev = t;
		}
	}
}
