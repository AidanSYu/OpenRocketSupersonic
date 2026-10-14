package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import info.openrocket.core.util.TestLog;

/**
 * {@link TransonicFinWaveDrag} against its source chart and against independent wing data.
 */
public class TransonicFinWaveDragTest {

	/**
	 * USAF DATCOM p. 4.1.5.1-9, sample problem: the zero-taper wing of NACA TN 3529 (A = 4,
	 * NACA 63A006, A (t/c)^(1/3) = 1.568). The table lists sqrt|M^2 - 1| / (t/c)^(1/3) and the
	 * values of C_Dw / (t/c)^(5/3) DATCOM read off Fig. 4.1.5.1-29. Our digitization of the same
	 * chart lies up to 0.16 above DATCOM's readings on the steep flank (M 0.9-0.95), which is a
	 * 0.03 shift in xi, the reading accuracy of the scanned chart; it agrees within 0.05 elsewhere.
	 */
	@ParameterizedTest(name = "DATCOM sample M={0}: F={2}")
	@CsvSource({
			"0.90, -1.11, 0.58", "0.925, -0.97, 1.10", "0.95, -0.80, 1.95", "0.975, -0.57, 2.75",
			"1.00, 0.0, 3.02", "1.05, 0.82, 3.10", "1.10, 1.17, 3.12",
	})
	void reproducesDatcomSampleProblem(double mach, double xi, double f) {
		double tau = 0.06;
		assertEquals(xi, TransonicFinWaveDrag.xi(mach, tau), 0.01, "similarity variable");
		double v = TransonicFinWaveDrag.similarityFunction(xi, 1.568);
		TestLog.printf("DATCOM sample M %.3f xi %+.2f: DATCOM %.2f, table %.2f%n", mach, xi, f, v);
		assertEquals(f, v, 0.2);
	}

	/**
	 * Independent check: minimum pressure drag of the unswept tapered wings of Nelson, Allen &amp;
	 * Krumm, NACA TN 3529 (Ames 16-ft transonic bump, NACA 63A00x, R 1.4-2.0e6), Fig. 14(a) (8 %)
	 * and 14(c) (4 %), read at the mean of the taper ratios (the report finds no consistent taper
	 * effect). The chart was built from the rectangular wings of the same programme (NACA Report
	 * 1253), so this tests its transfer to tapered planforms. Agreement is within 35 % or 0.0015,
	 * which is the spread TN 3529 itself reports between its bump data and full-span tunnel tests
	 * (a 0.025 shift in drag-divergence Mach number, p. 5).
	 */
	@ParameterizedTest(name = "TN 3529 t/c={0} A={1} M={2}: CDp={3}")
	@CsvSource({
			"0.08, 2, 0.90, 0.006", "0.08, 2, 0.95, 0.018", "0.08, 2, 1.00, 0.028", "0.08, 2, 1.05, 0.032",
			"0.04, 2, 0.95, 0.0035", "0.04, 2, 1.00, 0.0095", "0.04, 2, 1.05, 0.0115",
			"0.04, 4, 0.95, 0.006", "0.04, 4, 1.00, 0.011", "0.04, 4, 1.05, 0.013",
	})
	void matchesTn3529UnsweptWings(double tau, double aspect, double mach, double data) {
		double a = aspect * Math.cbrt(tau);
		double v = Math.pow(tau, 5.0 / 3.0) * TransonicFinWaveDrag.similarityFunction(TransonicFinWaveDrag.xi(mach, tau), a);
		TestLog.printf("TN 3529 t/c %.2f A %.0f M %.2f: data %.4f, similarity %.4f%n", tau, aspect, mach, data, v);
		assertEquals(data, v, Math.max(0.35 * data, 0.0015));
	}

	@Test
	void riseFactorIsMonotoneAndBounded() {
		for (double tau : new double[] { 0.01, 0.03, 0.06, 0.1 }) {
			for (double a : new double[] { 0.2, 0.5, 0.8, 1.7, 3.5, 6 }) {
				double prev = 0;
				for (double m = 0.5; m <= 1.0 + 1e-9; m += 0.0025) {
					double r = TransonicFinWaveDrag.riseFactor(m, tau, a);
					assertTrue(r >= prev - 1e-12 && r <= 1.0, "monotone at M " + m);
					prev = r;
				}
				assertEquals(1.0, TransonicFinWaveDrag.riseFactor(1.0, tau, a), 1e-12);
			}
		}
	}

	@Test
	void onsetFollowsTheSimilarityRule() {
		// The rise starts at xi = -1.5: M 0.83 at t/c 0.05, M 0.91 at t/c 0.02 (thinner fins later).
		assertEquals(0.0, TransonicFinWaveDrag.riseFactor(0.82, 0.05, 1.0), 1e-12);
		assertTrue(TransonicFinWaveDrag.riseFactor(0.86, 0.05, 1.0) > 0);
		assertEquals(0.0, TransonicFinWaveDrag.riseFactor(0.90, 0.02, 1.0), 1e-12);
		assertTrue(TransonicFinWaveDrag.riseFactor(0.93, 0.02, 1.0) > 0);
	}

	@Test
	void slenderWingLimitIsProportionalToAspectRatio() {
		double f1 = TransonicFinWaveDrag.similarityFunction(0.0, 0.25);
		double f2 = TransonicFinWaveDrag.similarityFunction(0.0, 0.5);
		assertEquals(0.5, f1 / f2, 1e-12);
	}
}
