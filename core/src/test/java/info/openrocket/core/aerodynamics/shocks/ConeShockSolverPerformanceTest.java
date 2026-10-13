package info.openrocket.core.aerodynamics.shocks;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

import org.junit.jupiter.api.Test;

/**
 * Accuracy of the loosened (1e-9) Taylor-Maccoll cone solver, the extended cone
 * shock bracket, and the thread safety of the cone caches.
 */
public class ConeShockSolverPerformanceTest {

	/**
	 * {M, cone half-angle deg, shock angle rad, surface Mach, surface p/p1} from the
	 * former solver at 1e-12 tolerance. The shock angles agree with NACA 1135 Chart 5
	 * (e.g. M 2, 10 deg: 31.2 deg).
	 */
	private static final double[][] REFERENCE = {
			{ 1.5, 5.0, 0.730783852512, 1.457909504878, 1.062500859583 },
			{ 1.5, 10.0, 0.744662633084, 1.374839934955, 1.195012592115 },
			{ 2.0, 5.0, 0.525249137983, 1.941503280527, 1.095085743546 },
			{ 2.0, 10.0, 0.544649034059, 1.834028061739, 1.292518399569 },
			{ 2.0, 20.0, 0.659663572067, 1.567743018043, 1.911526881712 },
			{ 2.0, 30.0, 0.839138220249, 1.253584491125, 2.806370334424 },
			{ 3.0, 10.0, 0.378993867436, 2.710123814542, 1.551133371125 },
			{ 3.0, 20.0, 0.516872703280, 2.289954275091, 2.790899528414 },
			{ 3.0, 35.0, 0.794178841641, 1.593839733328, 5.718821515680 },
			{ 5.0, 10.0, 0.272415796097, 4.292164343602, 2.308306558988 },
			{ 5.0, 20.0, 0.435332664815, 3.375197709660, 5.558245647371 },
			{ 5.0, 40.0, 0.824352824361, 1.812032879242, 16.615296022336 },
			{ 8.0, 15.0, 0.313006348036, 5.198133211644, 7.547293104212 },
	};

	@Test
	void matchesTightToleranceReference() {
		for (double[] r : REFERENCE) {
			ObliqueShockSolver.ObliqueShockResult res =
					ObliqueShockSolver.solveCone(r[0], Math.toRadians(r[1]), 1.4);
			String id = "M=" + r[0] + " cone=" + r[1];
			assertEquals(r[2], res.beta, 1e-8 * r[2], id + " shock angle");
			assertEquals(r[3], res.m2, 1e-8 * r[3], id + " surface Mach");
			assertEquals(r[4], res.pressureRatio, 1e-8 * r[4], id + " surface pressure");
		}
	}

	@Test
	void coneWeakBranchBeyondWedgeDetachment() {
		// At M 2 the wedge shock detaches at a 64.7 deg shock angle (theta_max 23 deg),
		// but cones stay attached up to ~40.7 deg with shock angles near 69 deg. The
		// bracket used to end at the wedge limit and reported these cones as detached.
		double m = 2.0;
		double betaWedgeMax = Math.toDegrees(ObliqueShockSolver.betaFromTheta(m,
				ObliqueShockSolver.maxDeflectionAngle(m, 1.4) - 1e-9, 1.4, true));
		double prev = 0;
		for (double cone : new double[] { 38.0, 39.9, 40.3, 40.6 }) {
			double beta = Math.toDegrees(ObliqueShockSolver.coneShockAngle(m, Math.toRadians(cone), 1.4));
			assertTrue(beta > prev, "shock angle increases with cone angle");
			prev = beta;
		}
		assertTrue(prev > betaWedgeMax, "cone shock angle beyond the wedge limit: " + prev);
		assertThrows(IllegalArgumentException.class,
				() -> ObliqueShockSolver.coneShockAngle(m, Math.toRadians(41.5), 1.4));
		// detached results are cached too and keep throwing
		assertThrows(IllegalArgumentException.class,
				() -> ObliqueShockSolver.coneShockAngle(m, Math.toRadians(41.5), 1.4));
	}

	@Test
	void concurrentSolvesAgree() throws Exception {
		ExecutorService pool = Executors.newFixedThreadPool(4);
		try {
			List<Future<double[]>> futures = new ArrayList<>();
			for (int t = 0; t < 8; t++) {
				futures.add(pool.submit(() -> {
					double[] out = new double[50];
					for (int i = 0; i < out.length; i++) {
						out[i] = ObliqueShockSolver.solveCone(1.6 + 0.03 * i, Math.toRadians(12), 1.4).m2;
					}
					return out;
				}));
			}
			double[] first = futures.get(0).get();
			for (Future<double[]> f : futures) {
				double[] other = f.get();
				for (int i = 0; i < first.length; i++) {
					assertEquals(first[i], other[i], 0);
				}
			}
		} finally {
			pool.shutdown();
		}
	}
}
