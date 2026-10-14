package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.NoseCone;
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
}
