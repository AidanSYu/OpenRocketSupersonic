package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AblationConfig;
import info.openrocket.core.aerodynamics.BarrowmanDragCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.TestRockets;

/**
 * The face drag of a steep leading-edge wedge behind a subsonic leading edge
 * ({@link AblationConfig#subsonicEdgeWedgeFaceDrag}, {@link FinSetCalc#subsonicEdgeWedgeFaceCD}) against
 * measured zero-lift wave drag of double-wedge delta wings:
 * <ul>
 * <li>NACA Report 1238 (E.S. Love, "Investigations at Supersonic Speeds of 22 Triangular Wings
 * Representing Two Airfoil Sections for Each of 11 Apex Angles", 1955; supersedes RM L9D07, 1949).
 * Langley 9-inch tunnel, M 1.62, 1.92 and 2.40. The wedge-leading-edge series: 8 % thick double
 * wedges with the ridge at 18 % of the chord (wing 7 measured 7.8 %, Table I(a) note), semi-apex
 * angles 9.93-45.15 deg (Table I(a)), minimum drag from Table II, Reynolds numbers on the MAC from
 * the table on p. 3. Liquid-film and schlieren pictures put transition at the steep pressure rise
 * just behind the ridge line (pp. 4-5), so the friction is taken laminar to the ridge and turbulent
 * behind it, as Henderson did. The sting tare, not removed, is at most 10 % of the smallest minimum
 * drag (p. 2).</li>
 * <li>NACA RM L55D13 (Henderson 1955), seven 6 % rhombic delta wings, M 1.62, 1.93 and 2.41 (the
 * data of {@link FinThicknessWaveDragTest}).</li>
 * </ul>
 * In the edge-normal plane the leading-edge wedges of these wings turn the flow by theta_n of
 * 5-52 deg. Wings whose edge is well inside the Mach cone (M_n &lt; 0.7) and whose wedge is steep
 * (theta_n 24-52 deg) have 1.2-1.8 times the area rule's averaged linear-theory wave drag; with
 * the edge near sonic (M_n 0.7-1) the averaged theory alone meets or exceeds the data.
 */
public class SubsonicEdgeWedgeFaceDragTest extends BaseTestCase {

	/**
	 * NACA Report 1238 wedge-leading-edge wings: semi-apex angle (deg), Reynolds number on the MAC
	 * at M 1.62, 1.92, 2.40, and C_D,min at those Mach numbers.
	 */
	static final double[][] LOVE = {
			{ 9.93, 1.39e6, 1.25e6, 1.00e6, 0.0133, 0.0125, 0.0127 },
			{ 17.91, 1.39e6, 1.25e6, 1.00e6, 0.0184, 0.0186, 0.0179 },
			{ 21.96, 1.38e6, 1.23e6, 0.99e6, 0.0220, 0.0219, 0.0211 },
			{ 25.01, 1.20e6, 1.08e6, 0.86e6, 0.0255, 0.0256, 0.0238 },
			{ 27.92, 1.08e6, 0.96e6, 0.77e6, 0.0288, 0.0277, 0.0260 },
			{ 29.84, 1.00e6, 0.90e6, 0.72e6, 0.0309, 0.0291, 0.0272 },
			{ 32.15, 0.94e6, 0.84e6, 0.67e6, 0.0313, 0.0292, 0.0272 },
			{ 35.21, 0.86e6, 0.77e6, 0.62e6, 0.0352, 0.0333, 0.0301 },
			{ 38.01, 0.78e6, 0.70e6, 0.56e6, 0.0372, 0.0342, 0.0293 },
			{ 39.92, 0.74e6, 0.66e6, 0.53e6, 0.0388, 0.0355, 0.0325 },
			{ 45.15, 0.64e6, 0.57e6, 0.46e6, 0.0433, 0.0396, 0.0350 },
	};
	static final double[] LOVE_MACH = { 1.62, 1.92, 2.40 };
	static final double LOVE_RIDGE = 0.18;

	/** Accumulated errors of one group of points: area rule alone and with the face drag. */
	private static final class Stats {
		double sumAbs, sumAbsFace, sum, sumFace;
		int n;

		void add(double measured, double model, double withFace) {
			sumAbs += Math.abs(model / measured - 1);
			sumAbsFace += Math.abs(withFace / measured - 1);
			sum += model / measured - 1;
			sumFace += withFace / measured - 1;
			n++;
		}

		double mae() {
			return sumAbs / n;
		}

		double maeFace() {
			return sumAbsFace / n;
		}

		double bias() {
			return sum / n;
		}

		double biasFace() {
			return sumFace / n;
		}

		void print(String name) {
			TestLog.printf("%-34s n %2d: area rule mean |error| %.3f (bias %+.3f), with face drag %.3f (bias %+.3f)%n",
					name, n, mae(), bias(), maeFace(), biasFace());
		}
	}

	private final Stats love = new Stats();
	private final Stats henderson = new Stats();
	private final Stats subsonicEdge = new Stats();
	private final Stats wellInside = new Stats();
	private final Stats nearSonic = new Stats();

	/** Wave drag of a delta wing with and without the face drag; records the point in the groups. */
	private void point(Stats set, String tag, double lambda, double ridge, double tau, double mach, double measured) {
		FinThicknessWaveDrag wing = FinThicknessWaveDragTest.delta(lambda, ridge, tau);
		double beta = Math.sqrt(mach * mach - 1);
		double cosLE = Math.cos(Math.toRadians(lambda));
		double model = wing.planformCD(beta);
		double face = tau * FinSetCalc.subsonicEdgeWedgeFaceCD(mach, cosLE, tau / 2 / ridge,
				wing.leadingAveragingLiftPlanformCD(beta) / tau);
		double machNormal = mach * cosLE;
		TestLog.printf("%-8s Lambda %.1f ridge %.2f M %.2f M_n %.3f theta_n %4.1f: wave %.4f, area rule %.4f (%+.0f %%), "
				+ "with face %.4f (%+.0f %%)%n", tag, lambda, ridge, mach, machNormal,
				Math.toDegrees(Math.atan(tau / 2 / ridge / cosLE)), measured, model, 100 * (model / measured - 1),
				model + face, 100 * ((model + face) / measured - 1));
		set.add(measured, model, model + face);
		if (machNormal < 1) {
			subsonicEdge.add(measured, model, model + face);
			if (machNormal < 0.7) {
				wellInside.add(measured, model, model + face);
			} else {
				nearSonic.add(measured, model, model + face);
				// The averaging has taken over: the face term has handed over completely
				assertEquals(0.0, face, 1e-12, tag + " M " + mach);
			}
		} else {
			assertEquals(0.0, face, 0.0, tag + " M " + mach);
		}
	}

	@Test
	public void deltaWingsOfReport1238AndRmL55D13() {
		// The premise (the area rule alone low well inside the Mach cone) as the face drag was derived,
		// with the transonic edge-sonic band. With the band extended to shock attachment
		// (AblationConfig.finWaveDragAttachmentBand, EdgeSonicAttachmentBandTest) the averaging carries part
		// of that drag and the area rule alone is about 10 % low there.
		AblationConfig.finWaveDragAttachmentBand = false;
		allPoints();
		assertTrue(wellInside.bias() < -0.18, "premise: area rule alone low, " + wellInside.bias());
		AblationConfig.reset();

		for (Stats st : new Stats[] { love, henderson, subsonicEdge, wellInside, nearSonic }) {
			st.sumAbs = st.sumAbsFace = st.sum = st.sumFace = 0;
			st.n = 0;
		}
		allPoints();
		love.print("NACA Report 1238 (33 points)");
		henderson.print("NACA RM L55D13 (21 points)");
		subsonicEdge.print("subsonic leading edge, M_n < 1");
		wellInside.print("  M_n < 0.7");
		nearSonic.print("  0.7 <= M_n < 1");

		// The subsonic-edge points: the face drag removes most of the area rule's error there
		assertTrue(subsonicEdge.maeFace() < 0.13, "subsonic-edge mean error " + subsonicEdge.maeFace());
		assertTrue(subsonicEdge.maeFace() < 0.75 * subsonicEdge.mae(),
				subsonicEdge.maeFace() + " vs area rule alone " + subsonicEdge.mae());
		assertTrue(wellInside.maeFace() < 0.11, "M_n < 0.7 mean error " + wellInside.maeFace());
		assertTrue(Math.abs(wellInside.biasFace()) < 0.11, "M_n < 0.7 bias " + wellInside.biasFace());
		// Each data set improves
		assertTrue(love.maeFace() < love.mae(), "Report 1238 " + love.maeFace() + " vs " + love.mae());
		assertTrue(henderson.maeFace() < 0.08, "L55D13 mean error " + henderson.maeFace());
		assertTrue(henderson.maeFace() < henderson.mae(), "L55D13 " + henderson.maeFace() + " vs " + henderson.mae());
	}

	private void allPoints() {
		for (int i = 0; i < LOVE.length; i++) {
			double[] w = LOVE[i];
			double tau = i == 6 ? 0.078 : 0.08;
			for (int j = 0; j < 3; j++) {
				double friction = FinThicknessWaveDragTest.deltaFriction(LOVE_RIDGE, w[1 + j], LOVE_MACH[j]);
				point(love, "R1238-" + (i + 1), 90 - w[0], LOVE_RIDGE, tau, LOVE_MACH[j], w[4 + j] - friction);
			}
		}
		for (double[] w : FinThicknessWaveDragTest.L55D13) {
			for (int j = 0; j < 3; j++) {
				double mach = FinThicknessWaveDragTest.L55D13_MACH[j];
				double friction = FinThicknessWaveDragTest.deltaFriction(1 - w[1], w[2 + j], mach);
				point(henderson, "L55D13", 90 - w[0], 1 - w[1], 0.06, mach, w[5 + j] - friction);
			}
		}
	}

	@AfterEach
	public void resetSwitches() {
		AblationConfig.reset();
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

	private static double pressureCD(TrapezoidFinSet fins, double mach) {
		FlightConditions c = new FlightConditions(((Rocket) fins.getRoot()).getSelectedConfiguration());
		c.setMach(mach);
		return new FinSetCalc(fins).calculatePressureCD(c, BarrowmanDragCalculator.calculateStagnationCD(mach),
				BarrowmanDragCalculator.calculateBaseCD(mach), new WarningSet());
	}

	@Test
	public void steepBevelBehindSubsonicEdgeCarriesItsFaceDrag() {
		TrapezoidFinSet fins = kinselFins();
		FinSetCalc calc = new FinSetCalc(fins);
		double cosLE = calc.cosGammaLead;
		double sonicEdgeMach = 1 / cosLE;
		assertEquals(53.6, Math.toDegrees(Math.acos(cosLE)), 0.1, "premise: leading-edge sweep");

		// At M 1.3 (M_n 0.77) the 45 deg bevel (59 deg in the normal plane) carries nearly its full
		// modified-Newtonian face drag Cp_max(M_n) sin^2(theta_n) cos^2(Lambda): with the transonic edge-sonic
		// band the averaging has barely lifted the leading share yet. (With the leading-edge bound at the
		// edge-normal Mach number, AblationConfig.finLeadingEdgeCapNormalMach, that bound, 0.85 Cp_max(M_n)
		// cos^2(Lambda), takes over before the full face drag is reached; it is off for this check.)
		double mach = 1.3;
		AblationConfig.finLeadingEdgeCapNormalMach = false;
		AblationConfig.finWaveDragAttachmentBand = false;
		AblationConfig.subsonicEdgeWedgeFaceDrag = false;
		double off = calc.waveDragPlanformCD(mach);
		AblationConfig.subsonicEdgeWedgeFaceDrag = true;
		double on = calc.waveDragPlanformCD(mach);
		// With the band extended to shock attachment (never, for a 59 deg wedge) the averaging carries that
		// nonlinear edge drag itself, and the face term hands over to it
		AblationConfig.finWaveDragAttachmentBand = true;
		double band = calc.waveDragPlanformCD(mach);
		AblationConfig.reset();
		double tau = fins.getThickness() / calc.getMACLength();
		double machNormal = mach * cosLE;
		double tanNormal = 1.0 / cosLE;
		double newtonian = BarrowmanDragCalculator.calculateStagnationCD(machNormal) / 0.85
				* tanNormal * tanNormal / (1 + tanNormal * tanNormal) * cosLE * cosLE;
		TestLog.printf("Kinsel fin, M %.2f: wave drag (planform) %.5f -> %.5f; Newtonian face %.5f%n", mach, off, on,
				tau * newtonian);
		assertTrue(on - off > 0.85 * tau * newtonian && on - off <= tau * newtonian * (1 + 1e-9),
				"face drag " + (on - off) + " vs Newtonian " + tau * newtonian);
		assertTrue(band - off > 0.85 * tau * newtonian, "attachment band " + band + " vs " + off);

		// Nothing changes at or above the sonic leading edge, or in the subsonic regime
		for (double m : new double[] { 0.5, 0.8, sonicEdgeMach + 1e-3, 2.0, 3.0 }) {
			AblationConfig.subsonicEdgeWedgeFaceDrag = false;
			double a = pressureCD(fins, m);
			AblationConfig.subsonicEdgeWedgeFaceDrag = true;
			assertEquals(a, pressureCD(fins, m), 1e-15, "M " + m);
		}

		// Continuous in Mach through the transonic range, the hand-over and the sonic edge: the face
		// term adds no step of its own. (Without it the drag already climbs steeply where the
		// transonic rise starts, M 0.91-1.0, and where the area rule's edge-sonic band reaches the
		// stagnation cap, M 1.30-1.36; the face term softens the latter.)
		AblationConfig.subsonicEdgeWedgeFaceDrag = false;
		double prevOff = pressureCD(fins, 0.85);
		AblationConfig.subsonicEdgeWedgeFaceDrag = true;
		double prevOn = pressureCD(fins, 0.85);
		for (double m = 0.851; m <= 3.0; m += 0.001) {
			AblationConfig.subsonicEdgeWedgeFaceDrag = false;
			double cdOff = pressureCD(fins, m);
			AblationConfig.subsonicEdgeWedgeFaceDrag = true;
			double cdOn = pressureCD(fins, m);
			double stepOn = Math.abs(cdOn - prevOn);
			assertTrue(stepOn <= Math.max(Math.abs(cdOff - prevOff), 0.005 * cdOn) * (1 + 1e-9),
					"step at M " + m + ": " + prevOn + " -> " + cdOn);
			prevOff = cdOff;
			prevOn = cdOn;
		}
	}
}
