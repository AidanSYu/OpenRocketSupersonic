package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/**
 * The Mach-box solver behind {@link SupersonicFinLift} against exact linearised supersonic
 * wing theory and the DATCOM design charts.
 */
@Tag("slow") // ~50 s of Mach-box solves; run with -Pslow
public class MachBoxWingLiftTest {

	private static final int ROWS = 120;
	private static final int MIN_SPAN = 8;
	private static final int MAX_SPAN = 100;

	/**
	 * Rectangular wing with the tip Mach cones clear of each other (beta A &gt;= 1): beta CNa / 4 =
	 * 1 - 1 / (2 beta A). Bonney, "Aerodynamic characteristics of rectangular wings at supersonic
	 * speeds", J. Aeronaut. Sci. 14 (1947) 110-116; also NACA Report 1135 notes and DATCOM
	 * figure 4.1.3.2-56g.
	 */
	@Test
	void rectangularWingMatchesBonney() {
		for (double betaA : new double[] { 1.0, 1.5, 2.0, 3.0, 5.0 }) {
			double exact = 1 - 1 / (2 * betaA);
			assertEquals(exact, MachBoxWingLift.betaCNaOver4(betaA, 0, 1, ROWS, MIN_SPAN, MAX_SPAN), 0.005 * exact,
					"beta A " + betaA);
		}
	}

	/**
	 * Delta wing (trailing edge unswept, A tan(Lambda_LE) = 4): beta CNa / 4 = 1 with supersonic
	 * leading edges and pi m / (2 E(sqrt(1 - m^2))) with subsonic ones, m = beta cot(Lambda_LE)
	 * (Stewart, Q. Appl. Math. 4 (1946) 246-254; Puckett &amp; Stewart, J. Aeronaut. Sci. 14
	 * (1947) 567-578). The subsonic-leading-edge case exercises the diaphragm.
	 */
	@Test
	void deltaWingMatchesPuckettAndStewart() {
		for (double m : new double[] { 0.3, 0.5, 0.7, 0.9, 1.2, 2.0 }) {
			double exact = FinSetCalc.subsonicLeadingEdgeLiftRatio(m);
			// A = 4 cot(Lambda) for a delta, so beta A = 4 m
			double mb = MachBoxWingLift.betaCNaOver4(4 * m, 4, 0, ROWS, MIN_SPAN, MAX_SPAN);
			assertEquals(exact, mb, 0.015, "m " + m);
		}
	}

	/**
	 * Slender-wing limit: as beta A goes to 0 the lift-curve slope tends to pi A / 2 (R. T. Jones,
	 * NACA Report 835), beta CNa / 4 to pi beta A / 8, for any planform whose span is greatest
	 * at the trailing edge.
	 */
	@Test
	void lowBetaATendsToSlenderWingTheory() {
		double betaA = 0.125;
		double slender = Math.PI * betaA / 8;
		assertEquals(slender, MachBoxWingLift.betaCNaOver4(betaA, 0, 1, ROWS, MIN_SPAN, MAX_SPAN), 0.02 * slender);
		assertEquals(slender, MachBoxWingLift.betaCNaOver4(betaA, 0.1, 0.5, ROWS, MIN_SPAN, MAX_SPAN), 0.03 * slender);
	}

	/**
	 * Theoretical normal-force-curve slopes read from DATCOM figures 4.1.3.2-56 in the sample
	 * problems of Section 4.1.3.2 (USAF Stability and Control DATCOM, Finck 1978; paper/data/pdf,
	 * Section 4): pages 4.1.3.2-15 (rectangular A 4 at M 1.4), 4.1.3.2-17 (A 2.67, taper 0.2,
	 * 45 deg at M 1.4), 4.1.3.2-30 (A 3.5, taper 0.2, 51.63 deg at M 2.01), 4.1.3.2-35 (A 2.73,
	 * taper 0.4, 32.16 deg at M 1.4), page 4.3.2.2-22 (A 0.463, taper 0.374, 70.67 deg and A 3.13,
	 * taper 0.254, 51.63 deg at M 2.01), page 4.1.4.2-19 (A 0.407, taper 0.475, 74.6 deg at
	 * M 1.82) and page 4.3.1.4-5 (A 0.97, taper 0.354, tan(Lambda_LE) 1.963 at M 1.97).
	 * Where the leading edge is subsonic the chart
	 * ordinate is tan(Lambda_LE) CNa, otherwise beta CNa. Chart readings interpolated across two or
	 * three charts carry a few percent of reading error; the A 0.463 case, interpolated across
	 * three charts in the tip-root interaction region, is held to 10 %.
	 */
	@Test
	void reproducesDatcomChartReadings() {
		// A, taper, Lambda_LE (deg), beta, CNa per rad from DATCOM, tolerance
		double[][] cases = {
				{ 4.0, 1.0, 0.0, 0.98, 3.50 / 0.98, 0.03 },
				{ 2.67, 0.2, 45.0, 0.98, 3.55 / 1.0, 0.04 },
				{ 3.5, 0.2, 51.63, 1.744, 4.24 / 1.744, 0.03 },
				{ 3.13, 0.254, 51.63, 1.744, 4.18 / 1.744, 0.03 },
				{ 0.463, 0.374, 70.67, 1.744, 0.807, 0.10 },
				{ 0.407, 0.475, 74.6, 1.52, 2.67 / Math.tan(Math.toRadians(74.6)), 0.04 },
				{ 0.97, 0.354, Math.toDegrees(Math.atan(1.963)), 1.70, 3.175 / 1.963, 0.04 },
				{ 2.73, 0.40, 32.16, 0.98, 3.42 / 0.98, 0.04 },
		};
		for (double[] c : cases) {
			double a = c[0], taper = c[1], tanLE = Math.tan(Math.toRadians(c[2])), beta = c[3];
			double cna = 4 / beta * MachBoxWingLift.betaCNaOver4(beta * a, a * tanLE, taper, ROWS, MIN_SPAN, MAX_SPAN);
			assertEquals(c[4], cna, c[5] * c[4], String.format("A %.3f taper %.3f LE %.1f beta %.3f", a, taper,
					c[2], beta));
		}
	}
}
