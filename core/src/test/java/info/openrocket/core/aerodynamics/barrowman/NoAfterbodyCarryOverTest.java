package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.ValidationLedger;

/**
 * Supersonic body carry-over of fins that end at the body base, against the wing-body
 * combinations with no afterbody of Pitts, Nielsen &amp; Kaattari, NACA Report 1307 (1957),
 * Table II.
 * <p>
 * Report 1307 obtains the no-afterbody carry-over K_B(W) by integrating the planar-model
 * pressures of eqs. 23 and 25 only up to the root trailing edge (eqs. 30-31, chart 4(b)),
 * and states that with it the flagged no-afterbody points of its figure 16 "fall more in
 * line with the other correlation points". Table II lists, for each combination, the
 * K_B(W), K_W(B), wing-alone (beta C_L,alpha)_W and nose (beta C_L,alpha)_N the report used,
 * and the measured (beta C_L,alpha)_C of the combination. The combinations whose panels end
 * at the body base (sketches of Table II(a) and (c)) are:
 * <ul>
 * <li>3a-c: 45 deg triangular wing, r/s = 0.254, M 1.2 / 1.4 / 1.7 (Ames 6 x 6 ft);</li>
 * <li>24, 25: rectangular fins of 14- and 18-caliber rockets, r/s = 0.333 / 0.200, M 2.0
 * (Jaeger &amp; Brown, NAVORD Report 1211);</li>
 * <li>31, 32: trapezoidal fins, 45 and 70 deg sweep, M 1.93 (Langley 9 in.).</li>
 * </ul>
 * Combinations 29a-b are also at the base but are left out: their tabulated K_B(W) cannot
 * be reproduced from the listed beta A, sweep and taper (0.34 / 0.26 against 0.31 / 0.16),
 * so their planform is not fully given by the table.
 * <p>
 * The geometry follows from the table with the semispan s = 1: exposed semispan 1 - r/s,
 * body diameter 2 r/s, root chord 4 (1 - r/s) / (A (1 + lambda)) from the aspect ratio of
 * the exposed panels joined, and the carry-over is that of two panels relative to the
 * wing-alone lift (beta C_L,alpha)_W S_W / beta.
 */
public class NoAfterbodyCarryOverTest {

	/**
	 * Report 1307 Table II(a)-(d): {Mach, beta A, Lambda_LE (deg), lambda, r/s, K_B(W),
	 * (beta C_L,alpha)_W, (beta C_L,alpha)_N, (beta C_L,alpha)_C measured}.
	 */
	private static final double[][] NO_AFTERBODY = {
			{ 1.20, 2.66, 45, 0, 0.254, 0.20, 3.10, 0.48, 4.91 },
			{ 1.40, 3.92, 45, 0, 0.254, 0.18, 3.96, 0.71, 6.21 },
			{ 1.70, 5.50, 45, 0, 0.254, 0.14, 4.00, 1.00, 7.26 },
			{ 2.00, 1.73, 0, 1, 0.333, 0.25, 2.84, 0.68, 5.48 },
			{ 2.00, 3.46, 0, 1, 0.200, 0.11, 3.42, 0.34, 4.88 },
			{ 1.93, 3.16, 45, 0.352, 0.388, 0.16, 3.67, 1.99, 6.80 },
			{ 1.93, 1.03, 70, 0.400, 0.356, 0.41, 1.94, 0.49, 3.90 },
	};
	private static final String[] NAMES = { "3a", "3b", "3c", "24", "25", "31", "32" };

	/** K_B(W) of the planar model cut at the root trailing edge (no afterbody). */
	private static double noAfterbodyKBW(double[] row) {
		double beta = Math.sqrt(row[0] * row[0] - 1);
		double aspect = row[1] / beta;
		double taper = row[3];
		double exposed = 1 - row[4];
		double rootChord = 4 * exposed / (aspect * (1 + taper));
		double wingArea = exposed * rootChord * (1 + taper);
		double wingLift = row[6] / beta * wingArea;
		double tanLE = Math.tan(Math.toRadians(row[2]));
		double carry = PittsNielsenKaattari.supersonicCarryOver(beta, tanLE, 2 * row[4], rootChord, 0.0)[0];
		return 2 * carry / wingLift;
	}

	/**
	 * The planar model cut at the body end reproduces the K_B(W) that Report 1307 used for its
	 * no-afterbody combinations. The table gives two decimals read from chart 4(b); 3a, with a
	 * nearly sonic subsonic leading edge, is 0.021 off, the rest within 0.009.
	 */
	@Test
	public void reproducesReport1307NoAfterbodyCarryOver() {
		StringBuilder rows = new StringBuilder();
		for (int i = 0; i < NO_AFTERBODY.length; i++) {
			double kbw = noAfterbodyKBW(NO_AFTERBODY[i]);
			rows.append(String.format(" %s %.3f/%.2f", NAMES[i], kbw, NO_AFTERBODY[i][5]));
			assertEquals(NO_AFTERBODY[i][5], kbw, 0.025, NAMES[i]);
		}
		TestLog.println("Report 1307 Table II no-afterbody K_B(W), model/report:" + rows);
	}

	/**
	 * Measured combination lift of the fins-at-the-base combinations against the report's
	 * build-up (beta C_L,alpha)_C = N + (K_W(B) + K_B(W)) W, with the slender-body K_W(B) and
	 * either the no-afterbody planar K_B(W) or the slender-body K_B(W). The no-afterbody
	 * carry-over is within the 6 % gate (the measured figure is in the generated validation table);
	 * the slender-body one, which ignores where the body ends, overestimates every combination
	 * (mean error about +10 %).
	 */
	@Test
	public void noAfterbodyCarryOverMatchesFinsAtTheBaseCombinations() {
		double sumCut = 0;
		double sumSlender = 0;
		StringBuilder rows = new StringBuilder();
		for (int i = 0; i < NO_AFTERBODY.length; i++) {
			double[] row = NO_AFTERBODY[i];
			double tau = row[4];
			double kwb = PittsNielsenKaattari.kWBSlenderBody(tau);
			double cut = row[7] + (kwb + noAfterbodyKBW(row)) * row[6];
			double slender = row[7] + (kwb + PittsNielsenKaattari.kBWSlenderBody(tau)) * row[6];
			ValidationLedger.point("report1307-fins-at-base", NAMES[i], cut, row[8]);
			double errCut = (cut - row[8]) / row[8];
			double errSlender = (slender - row[8]) / row[8];
			sumCut += Math.abs(errCut);
			sumSlender += Math.abs(errSlender);
			rows.append(String.format(" %s %+.1f/%+.1f", NAMES[i], 100 * errCut, 100 * errSlender));
		}
		double maeCut = 100 * sumCut / NO_AFTERBODY.length;
		double maeSlender = 100 * sumSlender / NO_AFTERBODY.length;
		TestLog.println(String.format("Report 1307 fins-at-base CLa error %% (cut/slender):%s MAE %.1f/%.1f",
				rows, maeCut, maeSlender));
		assertTrue(maeCut <= 6.0, String.format("no-afterbody MAE %.1f%%:%s", maeCut, rows));
		assertTrue(maeCut < 0.6 * maeSlender, String.format("cut %.1f%% vs slender %.1f%%", maeCut, maeSlender));
	}
}
