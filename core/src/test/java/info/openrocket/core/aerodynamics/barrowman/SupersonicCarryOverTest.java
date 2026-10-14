package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.aerodynamics.ShockGeometry;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.PodSet;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.startup.Application;

/**
 * Supersonic fin-body carry-over after NACA Report 1307 (Pitts, Nielsen &amp; Kaattari 1957)
 * and its use in the fin-set normal force.
 */
public class SupersonicCarryOverTest {

	@BeforeAll
	public static void setup() {
		Application.setInjector(Guice.createInjector(new ServicesForTesting(), new PluginModule()));
	}

	/**
	 * Report 1307 eq. 24 (supersonic leading edge, afterbody past the region of influence),
	 * written as K_B(W) (beta C_La)_W (1 + lambda) (s/r - 1) = 4 beta L / (q alpha c_r d).
	 */
	private static double eq24(double bm, double bdc) {
		double root = Math.sqrt(bm * bm - 1);
		double a = bm / (1 + bm) * Math.pow(((bm + 1) * bdc + bm) / bm, 2)
				* Math.acos((1 + (1 + bm) * bdc) / (bm + (bm + 1) * bdc));
		double b = root / (bm + 1) * (Math.sqrt(1 + 2 * bdc) - 1);
		double c = root / bm * bdc * bdc * acosh(1 + 1 / bdc);
		double e = bm / (1 + bm) * Math.acos(1 / bm);
		return 8 * bm / (Math.PI * root * bdc) * (a + b - c - e);
	}

	/** Report 1307 eq. 26 (subsonic leading edge, long afterbody), same normalisation. */
	private static double eq26(double bm, double bdc) {
		double g = (bm + (1 + bm) * bdc) / bm;
		double h = (1 + bm) / bm * bdc;
		double bracket = Math.pow(g, 1.5) + Math.pow(g, 0.5) - 2 - h * h * atanh(Math.sqrt(1 / g));
		return 16 * Math.pow(bm / (1 + bm), 2) / (Math.PI * bdc) * bracket;
	}

	private static double acosh(double x) {
		return Math.log(x + Math.sqrt(x * x - 1));
	}

	private static double atanh(double x) {
		return 0.5 * Math.log((1 + x) / (1 - x));
	}

	private static double planarModel(double beta, double m, double d, double cr, double afterbody) {
		double lift = PittsNielsenKaattari.supersonicCarryOver(beta, 1 / m, d, cr, afterbody)[0];
		return 4 * beta * lift / (cr * d);
	}

	@Test
	public void planarModelMatchesReport1307SupersonicEdgeClosedForm() {
		double cr = 0.1;
		for (double beta : new double[] { 1.5, 2.5, 4.0 }) {
			for (double m : new double[] { 1.0, 2.0, 5.0 }) {
				double bm = beta * m;
				if (bm <= 1.05) {
					continue;
				}
				for (double bdc : new double[] { 0.3, 1.0, 2.5 }) {
					double d = bdc * cr / beta;
					double expected = eq24(bm, bdc);
					assertEquals(expected, planarModel(beta, m, d, cr, Double.POSITIVE_INFINITY),
							2e-3 * expected, "beta m = " + bm + ", beta d / c_r = " + bdc);
				}
			}
		}
	}

	@Test
	public void planarModelMatchesReport1307SubsonicEdgeClosedForm() {
		double cr = 0.1;
		double beta = 1.2;
		for (double m : new double[] { 0.2, 0.5, 0.75 }) {
			for (double bdc : new double[] { 0.3, 1.0, 2.5 }) {
				double d = bdc * cr / beta;
				double expected = eq26(beta * m, bdc);
				assertEquals(expected, planarModel(beta, m, d, cr, Double.POSITIVE_INFINITY),
						2e-3 * expected, "beta m = " + beta * m + ", beta d / c_r = " + bdc);
			}
		}
	}

	@Test
	public void carryOverIsContinuousThroughSonicLeadingEdge() {
		double lo = PittsNielsenKaattari.supersonicCarryOver(2.0, 2.0 * (1 - 1e-3), 0.05, 0.1, 0.0)[0];
		double hi = PittsNielsenKaattari.supersonicCarryOver(2.0, 2.0 * (1 + 1e-3), 0.05, 0.1, 0.0)[0];
		assertEquals(lo, hi, 5e-3 * lo);
	}

	@Test
	public void bodyEndingAtTrailingEdgeTruncatesCarryOver() {
		// Report 1307 eqs. 30 vs 24: with no afterbody the region behind the root chord is lost
		double beta = 3.0;
		double d = 0.05;
		double cr = 0.06;
		double[] none = PittsNielsenKaattari.supersonicCarryOver(beta, 0.5, d, cr, 0.0);
		double[] some = PittsNielsenKaattari.supersonicCarryOver(beta, 0.5, d, cr, 0.05);
		double[] longBody = PittsNielsenKaattari.supersonicCarryOver(beta, 0.5, d, cr, Double.POSITIVE_INFINITY);
		assertTrue(none[0] < some[0] && some[0] < longBody[0]);
		// Without afterbody the carry-over acts on the body alongside the root chord
		assertTrue(none[1] > 0 && none[1] < cr);
		// With it, part of it acts behind the trailing edge
		assertTrue(longBody[1] > none[1]);
	}

	private static TrapezoidFinSet finnedBody(double afterbody) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 0.3, 0.05);
		stage.addChild(nose);
		BodyTube body = new BodyTube(1.0 + afterbody, 0.05, 0.001);
		stage.addChild(body);
		TrapezoidFinSet fins = new TrapezoidFinSet(4, 0.15, 0.08, 0.07, 0.1);
		fins.setCrossSection(FinSet.CrossSection.SQUARE);
		fins.setThickness(0.003);
		fins.setAxialMethod(AxialMethod.BOTTOM);
		fins.setAxialOffset(-afterbody);
		body.addChild(fins);
		rocket.enableEvents();
		return fins;
	}

	@Test
	public void subsonicInterferenceIsBarrowman() {
		TrapezoidFinSet fins = finnedBody(0.0);
		FinSetCalc calc = new FinSetCalc(fins);
		double tau = 0.05 / 0.15;
		FinSetCalc.FinBodyInterference f = calc.computeFinBodyInterference(0.79, tau, 1.0, 1.0);
		assertEquals(1 + tau, f.finFactor, 0.0);
		assertEquals(0.0, f.slenderCarryOver, 0.0);
		assertEquals(0.0, f.supersonicCarryOver, 0.0);
	}

	@Test
	public void supersonicInterferenceAddsReport1307CarryOver() {
		// At M 3 the panels satisfy eq. 22 and get K_W(B) plus the supersonic carry-over,
		// which is smaller than the slender-body K_B(W) when the body ends at the fins.
		TrapezoidFinSet fins = finnedBody(0.0);
		FinSetCalc calc = new FinSetCalc(fins);
		Rocket rocket = (Rocket) fins.getRoot();
		FlightConditions c = new FlightConditions(rocket.getSelectedConfiguration());
		c.setMach(3.0);
		double cna1 = calc.calculateFinCNa1(c);
		double tau = 0.05 / 0.15;
		FinSetCalc.FinBodyInterference f = calc.computeFinBodyInterference(3.0, tau, cna1, c.getRefArea());
		assertEquals(PittsNielsenKaattari.kWBSlenderBody(tau), f.finFactor, 1e-12);
		assertEquals(0.0, f.slenderCarryOver, 1e-12);
		assertTrue(f.supersonicCarryOver > 0.02, "carry-over " + f.supersonicCarryOver);
		assertTrue(f.supersonicCarryOver < PittsNielsenKaattari.kBWSlenderBody(tau));
	}

	@Test
	public void bodyEndingAheadOfTrailingEdgeCutsTheRootChord() {
		// A panel overhanging the body end carries nothing over behind the body end
		double beta = Math.sqrt(3);
		double d = 0.1;
		double cr = 0.15;
		double[] flush = PittsNielsenKaattari.supersonicCarryOver(beta, 0.5, d, cr, 0.0);
		double[] overhang = PittsNielsenKaattari.supersonicCarryOver(beta, 0.5, d, cr, -0.05);
		assertTrue(overhang[0] < 0.7 * flush[0], "overhang " + overhang[0] + " vs flush " + flush[0]);
		assertTrue(overhang[1] < cr - 0.05, "carry-over CP ahead of the body end, was " + overhang[1]);
		// A body ending ahead of the root leading edge carries nothing
		assertEquals(0.0, PittsNielsenKaattari.supersonicCarryOver(beta, 0.5, d, cr, -0.2)[0], 0.0);
	}

	@Test
	public void overhangingFinsCarryLessThanFlushFins() {
		double[] carry = new double[2];
		double[] afterbodies = { 0.0, -0.05 };
		for (int i = 0; i < 2; i++) {
			TrapezoidFinSet fins = finnedBody(afterbodies[i]);
			FinSetCalc calc = new FinSetCalc(fins);
			FlightConditions c = new FlightConditions(((Rocket) fins.getRoot()).getSelectedConfiguration());
			c.setMach(2.0);
			carry[i] = calc.computeFinBodyInterference(2.0, 0.05 / 0.15, calc.calculateFinCNa1(c), c.getRefArea())
					.supersonicCarryOver;
		}
		assertTrue(carry[0] > 0.02, "test premise: carry-over active, was " + carry[0]);
		assertTrue(carry[1] < 0.7 * carry[0], "overhang " + carry[1] + " vs flush " + carry[0]);
	}

	/**
	 * Fins on a pod measure their afterbody on the pod, not on the core, whose aft end is what
	 * the shock-geometry pass reports.
	 */
	@Test
	public void podFinsUseTheirOwnBodyEnd() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.3, 0.05));
		BodyTube core = new BodyTube(1.0, 0.05, 0.001);
		stage.addChild(core);
		PodSet pods = new PodSet();
		core.addChild(pods);
		pods.setInstanceCount(2);
		pods.setRadiusOffset(0.15);
		pods.setAxialMethod(AxialMethod.TOP);
		pods.setAxialOffset(0.0);
		BodyTube pod = new BodyTube(0.5, 0.03, 0.001);
		pods.addChild(pod);
		TrapezoidFinSet fins = new TrapezoidFinSet(3, 0.1, 0.05, 0.04, 0.05);
		fins.setThickness(0.003);
		fins.setAxialMethod(AxialMethod.BOTTOM);
		fins.setAxialOffset(0.0);
		pod.addChild(fins);
		rocket.enableEvents();

		FlightConditions c = new FlightConditions(rocket.getSelectedConfiguration());
		c.setMach(3.0);
		FinSetCalc calc = new FinSetCalc(fins);
		double cna1 = calc.calculateFinCNa1(c);
		double tau = 0.03 / 0.08;
		FinSetCalc.FinBodyInterference ownBody = calc.computeFinBodyInterference(3.0, tau, cna1, c.getRefArea());
		calc.setShockGeometry(ShockGeometry.compute(rocket.getSelectedConfiguration(), c));
		FinSetCalc.FinBodyInterference withPass = calc.computeFinBodyInterference(3.0, tau, cna1, c.getRefArea());
		assertTrue(ownBody.supersonicCarryOver > 0, "test premise: carry-over active");
		assertEquals(ownBody.supersonicCarryOver, withPass.supersonicCarryOver, 1e-12);
		assertEquals(ownBody.carryOverCP, withPass.carryOverCP, 1e-12);
	}

	/**
	 * Shape of the total interference factor K_W(B) + K_B(W) in Mach, which adds to the
	 * transonic fin CNa hump (SUPERSONIC_MODELING.md 9c): Barrowman's 1 + tau to M 0.8 (subsonic
	 * parity; Barrowman leaves out the carry-over), rising to the slender-body (1 + tau)^2 by
	 * M 1.2, then falling where Report 1307's planar supersonic carry-over takes over (eq. 22
	 * parameter 4-5, from M 1.1 to 2 for these panels). This pins that shape: Barrowman below
	 * M 0.8, no rise above M 1.2, never above the slender-body value, and no step larger than
	 * 2% per 0.005 in Mach.
	 */
	@Test
	public void interferenceFactorRisesToTheSlenderBodyValueThenFalls() {
		double[][] panels = { { 0.15, 0.08, 0.07, 0.10, 0.0 }, { 0.15, 0.08, 0.07, 0.10, 0.5 },
				{ 0.15, 0.06, 0.0, 0.10, 0.0 }, { 0.15, 0.06, 0.10, 0.10, 0.0 }, { 0.30, 0.10, 0.25, 0.10, 0.0 },
				{ 0.10, 0.10, 0.0, 0.20, 0.0 }, { 0.20, 0.05, 0.15, 0.05, 0.0 } };
		for (double[] p : panels) {
			Rocket rocket = new Rocket();
			AxialStage stage = new AxialStage();
			rocket.addChild(stage);
			stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.3, 0.05));
			BodyTube body = new BodyTube(1.0 + p[4], 0.05, 0.001);
			stage.addChild(body);
			TrapezoidFinSet fins = new TrapezoidFinSet(4, p[0], p[1], p[2], p[3]);
			fins.setThickness(0.003);
			fins.setAxialMethod(AxialMethod.BOTTOM);
			fins.setAxialOffset(-p[4]);
			body.addChild(fins);
			rocket.enableEvents();
			FinSetCalc calc = new FinSetCalc(fins);
			double tau = 0.05 / (0.05 + p[3]);
			String panel = "panel cr " + p[0] + " ct " + p[1] + " sweep " + p[2] + " span " + p[3];

			double previous = Double.NaN;
			for (int k = 0; k <= 1580; k++) {
				double mach = 0.1 + 0.005 * k;
				FlightConditions c = new FlightConditions(rocket.getSelectedConfiguration());
				c.setMach(mach);
				FinSetCalc.FinBodyInterference f = calc.computeFinBodyInterference(mach, tau,
						calc.calculateFinCNa1(c), c.getRefArea());
				double total = f.finFactor + f.slenderCarryOver + f.supersonicCarryOver;
				// The slender-body value is a shape bound, not a law: Report 1307's planar
				// carry-over with an afterbody can exceed it (figure 5; Table II, combination 34a,
				// 1.04 against 1.00). The supersonic carry-over is an absolute lift expressed
				// relative to the panel lift, and with the finite-panel panel lift the panel with
				// a 0.5 m afterbody reaches 1 + 7.9e-6 of the bound at M 1.29.
				assertTrue(total <= (1 + tau) * (1 + tau) * (1 + 1e-4), panel + " above slender body at M " + mach);
				if (!Double.isNaN(previous)) {
					double step = (total - previous) / previous;
					assertTrue(Math.abs(step) < 0.02, panel + " step " + step + " at M " + mach);
					if (mach > 1.2 + 1e-9) {
						assertTrue(step < 5e-4, panel + " rises above M 1.2: " + step + " at M " + mach);
					}
				}
				if (mach <= 0.8) {
					assertEquals(1 + tau, total, 1e-12, panel + " Barrowman below M 0.8");
				}
				previous = total;
			}
		}
	}
}
