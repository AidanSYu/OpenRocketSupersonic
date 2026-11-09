package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AblationConfig;
import info.openrocket.core.aerodynamics.BarrowmanDragCalculator;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.TestRockets;
import info.openrocket.core.util.ValidationLedger;

/**
 * Two corrections to the supersonic fin thickness wave drag near a sonic leading edge.
 * <p>
 * <b>The edge-sonic band ends where the leading-edge shock attaches</b>
 * ({@link AblationConfig#finWaveDragAttachmentBand}). The area rule's edge-sonic averaging
 * ({@link FinThicknessWaveDrag}) spread linear theory's sonic-edge peak over the transonic band of the
 * small-disturbance theory, |M_n^2 - 1| &lt; ((gamma + 1) theta_n)^(2/3), with a window of at most half
 * of beta. On E.S. Love's 8 % delta wings (NACA Report 1238; 12.5 deg wedge leading edges, 17-52 deg
 * in the edge-normal plane) it was 25-34 % high from M_n 0.8 to 1.3, while the measured wave drag of
 * each wing is nearly flat in Mach number. Love's own explanation (p. 7): "regardless of whether the
 * leading edge is supersonic, until complete attachment of the shock is realized along the wing
 * leading edge, the flow at or near the leading edge is physically similar to the flow over
 * two-dimensional wings at high subsonic Mach numbers". Hoerner (Fluid-Dynamic Drag, pp. 16-28/29)
 * likewise finds "extended humps" where linear theory has peaks. A 20 deg normal-plane wedge carries an
 * attached shock only above M_n 1.8 (NACA Report 1135), far above the small-disturbance band (M_n 1.4);
 * the two agree only for thin edges (attachment at (M^2 - 1) / ((gamma + 1) theta)^(2/3) = 1.19 in the
 * small-disturbance theory, Vincenti and Wagoner, NACA TN 2339). The band of a leading edge therefore
 * runs to the attachment Mach number, and the averaging window may span it down to M = 1. Measured wave
 * drag (minimum drag less Henderson's laminar-to-ridge / turbulent friction) against the area rule with
 * the face drag of steep wedges ({@link FinSetCalc#subsonicEdgeWedgeFaceCD}):
 * <ul>
 * <li>NACA Report 1238 (Love 1955), 11 wings at M 1.62, 1.92, 2.40;</li>
 * <li>NACA RM L55D13 (Henderson 1955), 7 wings of 6 % at M 1.62, 1.93, 2.41;</li>
 * <li>NACA TN 3650 (Welsh 1956, free flight) in {@code NacaTn3650FinWaveDragTest}.</li>
 * </ul>
 * <p>
 * <b>The leading-edge bound takes the edge-normal Mach number</b>
 * ({@link AblationConfig#finLeadingEdgeCapNormalMach}): a HEXAGONAL fin's leading-edge share is bounded
 * by the flat-face stagnation drag Cp_stag cos^2(Lambda_LE) with Cp_stag at M_n = M cos(Lambda_LE), by
 * the independence principle (R.T. Jones, NACA Report 863), not at M.
 */
public class EdgeSonicAttachmentBandTest extends BaseTestCase {

	/** Accumulated relative errors of a group of points: with the switch off and on. */
	private static final class Stats {
		double sumAbsOff, sumAbsOn, sumOff, sumOn;
		int n;

		void add(double measured, double off, double on) {
			sumAbsOff += Math.abs(off / measured - 1);
			sumAbsOn += Math.abs(on / measured - 1);
			sumOff += off / measured - 1;
			sumOn += on / measured - 1;
			n++;
		}

		double maeOff() {
			return sumAbsOff / n;
		}

		double maeOn() {
			return sumAbsOn / n;
		}

		double biasOn() {
			return sumOn / n;
		}

		void print(String name) {
			TestLog.printf("%-26s n %2d: transonic band mean |error| %.3f (bias %+.3f), attachment band %.3f (bias %+.3f)%n",
					name, n, maeOff(), sumOff / n, maeOn(), biasOn());
		}
	}

	@AfterEach
	public void resetSwitches() {
		AblationConfig.reset();
	}

	/** Wave drag of a double-wedge delta wing with the face drag of its leading wedge, for the switch state. */
	private static double deltaWaveDrag(boolean attachmentBand, double lambda, double ridge, double tau, double mach) {
		AblationConfig.finWaveDragAttachmentBand = attachmentBand;
		FinThicknessWaveDrag wing = FinThicknessWaveDragTest.delta(lambda, ridge, tau);
		double beta = Math.sqrt(mach * mach - 1);
		double cosLE = Math.cos(Math.toRadians(lambda));
		return wing.planformCD(beta) + tau * FinSetCalc.subsonicEdgeWedgeFaceCD(mach, cosLE, tau / 2 / ridge,
				wing.leadingAveragingLiftPlanformCD(beta) / tau);
	}

	@Test
	public void deltaWingsNearTheSonicLeadingEdge() {
		Stats love = new Stats();
		Stats henderson = new Stats();
		Stats all = new Stats();
		String[] bandName = { "M_n < 0.7", "0.7 <= M_n < 0.9", "0.9 <= M_n < 1.1", "1.1 <= M_n < 1.4", "M_n >= 1.4" };
		double[] bandEdge = { 0.7, 0.9, 1.1, 1.4, Double.POSITIVE_INFINITY };
		Stats[] bands = new Stats[bandName.length];
		for (int b = 0; b < bands.length; b++) {
			bands[b] = new Stats();
		}
		for (int set = 0; set < 2; set++) {
			double[][] wings = set == 0 ? SubsonicEdgeWedgeFaceDragTest.LOVE : FinThicknessWaveDragTest.L55D13;
			for (int i = 0; i < wings.length; i++) {
				double[] w = wings[i];
				for (int j = 0; j < 3; j++) {
					double lambda = 90 - w[0];
					double ridge;
					double tau;
					double mach;
					double measured;
					if (set == 0) {
						ridge = SubsonicEdgeWedgeFaceDragTest.LOVE_RIDGE;
						tau = i == 6 ? 0.078 : 0.08;
						mach = SubsonicEdgeWedgeFaceDragTest.LOVE_MACH[j];
						measured = w[4 + j] - FinThicknessWaveDragTest.deltaFriction(ridge, w[1 + j], mach);
					} else {
						ridge = 1 - w[1];
						tau = 0.06;
						mach = FinThicknessWaveDragTest.L55D13_MACH[j];
						measured = w[5 + j] - FinThicknessWaveDragTest.deltaFriction(ridge, w[2 + j], mach);
					}
					double off = deltaWaveDrag(false, lambda, ridge, tau, mach);
					double on = deltaWaveDrag(true, lambda, ridge, tau, mach);
					double machNormal = mach * Math.cos(Math.toRadians(lambda));
					TestLog.printf("%s wing %2d Lambda %.1f M %.2f M_n %.3f: wave %.4f, transonic band %.4f (%+.0f %%), "
							+ "attachment band %.4f (%+.0f %%)%n", set == 0 ? "R1238 " : "L55D13", i + 1, lambda, mach,
							machNormal, measured, off, 100 * (off / measured - 1), on, 100 * (on / measured - 1));
					(set == 0 ? love : henderson).add(measured, off, on);
					ValidationLedger.point(set == 0 ? "report1238-delta-wave-drag" : "rm-l55d13-delta-wave-drag",
							String.format("wing %d M %.2f", i + 1, mach), on, measured);
					all.add(measured, off, on);
					int b = 0;
					while (machNormal >= bandEdge[b]) {
						b++;
					}
					bands[b].add(measured, off, on);
				}
			}
		}
		love.print("NACA Report 1238");
		henderson.print("NACA RM L55D13");
		all.print("both, 54 points");
		for (int b = 0; b < bands.length; b++) {
			bands[b].print("  " + bandName[b]);
		}

		// Love's thick wings: the transonic-band averaging 19 % off (bias +13 %), the attachment band 6 %
		assertTrue(love.maeOn() < 0.08, "Report 1238 mean error " + love.maeOn());
		assertTrue(love.maeOn() < 0.5 * love.maeOff(), "Report 1238 " + love.maeOn() + " vs " + love.maeOff());
		// Henderson's thinner wings, on which the averaging was validated, do not get worse
		assertTrue(henderson.maeOn() < henderson.maeOff(), "L55D13 " + henderson.maeOn() + " vs " + henderson.maeOff());
		assertTrue(henderson.maeOn() < 0.08, "L55D13 mean error " + henderson.maeOn());
		// The sonic-edge band itself, M_n 0.9-1.4 (the transonic-band averaging 19-23 % high there)
		for (int b = 2; b <= 3; b++) {
			assertTrue(bands[b].maeOn() < 0.08, bandName[b] + " mean error " + bands[b].maeOn());
			assertTrue(Math.abs(bands[b].biasOn()) < 0.05, bandName[b] + " bias " + bands[b].biasOn());
		}
		assertTrue(all.maeOn() < 0.07, "all 54 points " + all.maeOn());
	}

	@Test
	public void attachmentMachFollowsNacaReport1135() {
		// Maximum deflection of an attached oblique shock, gamma 1.4 (NACA Report 1135, Chart 2):
		// 12.11 deg at M 1.5, 22.97 deg at M 2, 34.07 deg at M 3; never above 45.58 deg
		assertEquals(1.5, FinThicknessWaveDrag.attachmentMach(Math.toRadians(12.11)), 0.005);
		assertEquals(2.0, FinThicknessWaveDrag.attachmentMach(Math.toRadians(22.97)), 0.005);
		assertEquals(3.0, FinThicknessWaveDrag.attachmentMach(Math.toRadians(34.07)), 0.01);
		assertTrue(Double.isInfinite(FinThicknessWaveDrag.attachmentMach(Math.toRadians(46))));
	}

	@Test
	public void stagnationPressureCoefficientIsExactAndContinuous() {
		// Isentropic p0/p and the Rayleigh pitot ratio (NACA Report 1135, Table I): 1.1862 at M 0.5,
		// 1.8929 at M 1, 5.6404 at M 2
		assertEquals(0.1862 / (0.7 * 0.25), FinSetCalc.stagnationPressureCoefficient(0.5), 2e-4);
		assertEquals(0.8929 / 0.7, FinSetCalc.stagnationPressureCoefficient(1.0), 2e-4);
		assertEquals(4.6404 / 2.8, FinSetCalc.stagnationPressureCoefficient(2.0), 2e-4);
		assertEquals(FinSetCalc.stagnationPressureCoefficient(1 - 1e-9), FinSetCalc.stagnationPressureCoefficient(1 + 1e-9),
				1e-6);
	}

	/** A-601 Kinsel's fins: 17 in root, 6 in tip, 7 in span, 9.5 in sweep, 0.25 in plate, 45 deg bevels. */
	private static TrapezoidFinSet kinselFins() {
		double in = 0.0254;
		Rocket rocket = TestRockets.makeEstesAlphaIII();
		TrapezoidFinSet fins = (TrapezoidFinSet) rocket.getChild(0).getChild(1).getChild(0);
		fins.setCrossSection(FinSet.CrossSection.HEXAGONAL);
		fins.setFinCount(4);
		fins.setRootChord(17 * in);
		fins.setTipChord(6 * in);
		fins.setHeight(7 * in);
		fins.setSweep(9.5 * in);
		fins.setThickness(0.25 * in);
		fins.setLeadingEdgeBevelLength(0.125 * in);
		fins.setTrailingEdgeBevelLength(0.125 * in);
		return fins;
	}

	@Test
	public void leadingEdgeBoundUsesTheEdgeNormalMachNumber() {
		// the switch is OFF by default (no data settle it); this checks the law it selects
		AblationConfig.finLeadingEdgeCapNormalMach = true;
		TrapezoidFinSet fins = kinselFins();
		double[][] st = FinSetCalc.planformStations(fins.getFinPoints());
		FinThicknessWaveDrag areaRule = FinThicknessWaveDrag.absoluteWedges(st[0], st[1], st[2], fins.getThickness(),
				fins.getLeadingEdgeBevelLength(), fins.getTrailingEdgeBevelLength());
		for (double mach = 1.05; mach <= 3.0; mach += 0.05) {
			FinSetCalc calc = new FinSetCalc(fins);
			double tau = fins.getThickness() / calc.getMACLength();
			double cos = calc.cosGammaLead;
			double beta = Math.sqrt(mach * mach - 1);
			double trailing = Math.min(Math.max(areaRule.trailingPlanformCD(beta), 0.0) / tau,
					BarrowmanDragCalculator.calculateBaseCD(mach));
			double leading = calc.waveDragPlanformCD(mach) / tau - trailing;
			double bound = 0.85 * FinSetCalc.stagnationPressureCoefficient(mach * cos) * cos * cos;
			assertTrue(leading <= bound * (1 + 1e-9), "M " + mach + ": leading-edge share " + leading + " > " + bound);
			if (mach >= 1.45) {
				// The 59 deg normal-plane bevel: the bound binds, as it did at the freestream value
				assertEquals(bound, leading, 1e-9 * bound, "M " + mach);
			}
		}
		// At M 2 the former, freestream bound is 19 % higher
		double cos = new FinSetCalc(fins).cosGammaLead;
		double ratio = BarrowmanDragCalculator.calculateStagnationCD(2.0)
				/ (0.85 * FinSetCalc.stagnationPressureCoefficient(2.0 * cos));
		TestLog.printf("Kinsel bevel, M 2: freestream / edge-normal stagnation bound %.3f%n", ratio);
		assertEquals(1.19, ratio, 0.02);
	}
}
