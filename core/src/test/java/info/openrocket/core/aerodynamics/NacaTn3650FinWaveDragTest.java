package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.barrowman.FinSetCalc;
import info.openrocket.core.aerodynamics.barrowman.FinThicknessWaveDrag;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.ValidationLedger;

/**
 * Supersonic wave drag of the 60 deg delta wings of NACA TN 3650 (C.J. Welsh, "Results of a Flight
 * Investigation to Determine the Zero-Lift Drag Characteristics of a 60 deg Delta Wing with NACA
 * 65-006 Airfoil Section and Various Double-Wedge Sections at Mach Numbers from 0.7 to 1.6", 1956;
 * rocket models at Wallops, R about 1e7 on the MAC), against the area-rule linear theory of
 * {@link FinThicknessWaveDrag}.
 * <p>
 * Geometry (Fig. 1): delta wing, leading edge swept 60 deg, trailing edge unswept, double-wedge
 * sections of constant thickness ratio, the ridge at 20, 50 or 80 % of the chord (t/c 0.06) and at
 * 50 % (t/c 0.03); two panels on a 5 in body. The wing is similar to its exposed part, so its drag
 * coefficient is that of the exposed wing on its own area.
 * <p>
 * Data: the measured wing drag, wing plus wing-body interference on the 200 sq in exposed area
 * (Figs. 5(a) and 6(a), solid lines, read at M 1.2-1.6), less the viscous drag of 0.006 that Welsh
 * adds to the theory (p. 5). The probable error is +-0.0013 at M 1.1 and +0.0035 / -0.0015 at M 1.4
 * (p. 4). Welsh's dashed theory curves (Puckett and Stewart's delta-wing theory, J. Aero. Sci. 14,
 * 1947, plus 0.006) are printed for comparison.
 * <p>
 * The leading edge is subsonic throughout (M_n = M cos 60 deg, 0.6-0.8). The face drag of the
 * leading-edge wedge ({@link FinSetCalc#subsonicEdgeWedgeFaceCD}) matters only on the 20 % ridge wing
 * (16.7 deg in the edge-normal plane) at M 1.2-1.3, and must bring it closer to these free-flight
 * data, which are independent of the tunnel data it was checked against.
 * <p>
 * This replaces an earlier test of the same name that modelled the wing as four 0.32 m fins and
 * compared against values that do not match the figures.
 */
public class NacaTn3650FinWaveDragTest {

	private static final double[] MACH = { 1.2, 1.3, 1.4, 1.5, 1.6 };
	/** {ridge fraction, t/c, wave drag at MACH (measured wing drag - 0.006), theory - 0.006 at MACH} */
	private static final double[][] DATA = {
			{ 0.5, 0.06, 0.0144, 0.0135, 0.0145, 0.0157, 0.0170, 0.0157, 0.0185, 0.0172, 0.0152, 0.0145 },
			{ 0.2, 0.06, 0.0104, 0.0119, 0.0137, 0.0147, 0.0161, 0.0084, 0.0088, 0.0094, 0.0102, 0.0114 },
			{ 0.8, 0.06, 0.0250, 0.0206, 0.0191, 0.0201, 0.0198, 0.0336, 0.0310, 0.0287, 0.0264, 0.0242 },
			{ 0.5, 0.03, 0.0067, 0.0049, 0.0045, 0.0056, 0.0063, 0.0050, 0.0048, 0.0045, 0.0042, 0.0040 },
	};

	private static FinThicknessWaveDrag delta(double ridge, double tau) {
		double cr = 1.0;
		double b = cr / Math.tan(Math.toRadians(60));
		return FinThicknessWaveDrag.scaledSection(new double[] { 0, b }, new double[] { 0, cr },
				new double[] { cr, cr }, tau, new double[] { 0, ridge, 1 }, new double[] { 0, 1, 0 }, Double.NaN);
	}

	@Test
	public void deltaWingWaveDrag() {
		double modelError = 0;
		double faceError = 0;
		double simpleSweepError = 0;
		for (double[] row : DATA) {
			double ridge = row[0];
			double tau = row[1];
			FinThicknessWaveDrag wing = delta(ridge, tau);
			double model = 0;
			double withFace = 0;
			double simpleSweep = 0;
			double measured = 0;
			for (int i = 0; i < MACH.length; i++) {
				double beta = Math.sqrt(MACH[i] * MACH[i] - 1);
				double m = wing.planformCD(beta);
				// With the face drag of the leading-edge wedge behind the subsonic edge (M_n 0.6-0.8 here)
				double f = m + tau * FinSetCalc.subsonicEdgeWedgeFaceCD(MACH[i], Math.cos(Math.toRadians(60)), tau / 2 / ridge,
						wing.leadingAveragingLiftPlanformCD(beta) / tau);
				// The former estimate, K tau^2 cot(Lambda_LE) (the leading edge is subsonic to M 2)
				double s = (1 / ridge + 1 / (1 - ridge)) * tau * tau / Math.tan(Math.toRadians(60));
				TestLog.printf("TN 3650 ridge %.1f t/c %.2f M %.1f: measured %.4f, Puckett-Stewart %.4f, model %.4f, "
						+ "with face drag %.4f, simple sweep %.4f%n", ridge, tau, MACH[i], row[2 + i], row[7 + i], m, f, s);
				ValidationLedger.point("tn3650-delta-wing-drag", String.format("ridge %.1f t/c %.2f M %.1f", ridge, tau, MACH[i]),
						f, row[2 + i]);
				model += m / MACH.length;
				withFace += f / MACH.length;
				simpleSweep += s / MACH.length;
				measured += row[2 + i] / MACH.length;
				if (tau < 0.05) {
					// The 3 % wing: within the stated probable error of the measurement
					assertTrue(Math.abs(m - row[2 + i]) <= 0.0035, "t/c 0.03 at M " + MACH[i]);
				}
			}
			if (tau > 0.05) {
				modelError += Math.abs(model / measured - 1) / 3;
				faceError += Math.abs(withFace / measured - 1) / 3;
				if (ridge < 0.3) {
					// The 20 % ridge: a 16.7 deg wedge in the edge-normal plane, the area rule alone about 20 %
					// low at M 1.2-1.3 (M_n 0.6-0.65); its face drag closes part of that
					assertTrue(Math.abs(withFace / measured - 1) < Math.abs(model / measured - 1),
							"ridge 0.2 with face " + withFace + " vs " + model + ", measured " + measured);
				}
				simpleSweepError += Math.abs(simpleSweep / measured - 1) / 3;
				assertTrue(Math.abs(model / measured - 1) < 0.25, "ridge " + ridge + ": model " + model
						+ " vs measured " + measured);
			}
		}
		TestLog.printf("TN 3650 6 %% wings, mean |error| over M 1.2-1.6: model %.3f, with face drag %.3f, simple sweep %.3f%n",
				modelError, faceError, simpleSweepError);
		assertTrue(faceError <= modelError, "face drag " + faceError + " vs " + modelError);
		assertTrue(modelError < simpleSweepError, "model " + modelError + " vs simple sweep " + simpleSweepError);

		// The edge-sonic band extended to shock attachment (AblationConfig.finWaveDragAttachmentBand, checked
		// against NACA Report 1238 and RM L55D13 in EdgeSonicAttachmentBandTest) must not make these
		// independent free-flight data worse than the transonic band alone did
		AblationConfig.finWaveDragAttachmentBand = false;
		try {
			double transonicBand = sixPercentFaceError();
			TestLog.printf("TN 3650 6 %% wings with face drag: transonic band %.3f, attachment band %.3f%n", transonicBand, faceError);
			assertTrue(faceError <= transonicBand, "attachment band " + faceError + " vs transonic band " + transonicBand);
		} finally {
			AblationConfig.reset();
		}
	}

	/** Mean |error| of the 6 % wings' wave drag with the face drag, averaged over M 1.2-1.6 per wing. */
	private static double sixPercentFaceError() {
		double error = 0;
		for (double[] row : DATA) {
			if (row[1] < 0.05) {
				continue;
			}
			FinThicknessWaveDrag wing = delta(row[0], row[1]);
			double withFace = 0;
			double measured = 0;
			for (int i = 0; i < MACH.length; i++) {
				double beta = Math.sqrt(MACH[i] * MACH[i] - 1);
				withFace += (wing.planformCD(beta) + row[1] * FinSetCalc.subsonicEdgeWedgeFaceCD(MACH[i],
						Math.cos(Math.toRadians(60)), row[1] / 2 / row[0], wing.leadingAveragingLiftPlanformCD(beta) / row[1]))
						/ MACH.length;
				measured += row[2 + i] / MACH.length;
			}
			error += Math.abs(withFace / measured - 1) / 3;
		}
		return error;
	}
}
