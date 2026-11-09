package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Locale;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.aerodynamics.AblationConfig;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.ValidationLedger;

/**
 * Transonic lift-curve slope of a single fin (no body interference) against the
 * transonic-similarity correlation of NACA Report 1253 (McDevitt, "A correlation by means of
 * transonic similarity rules of the experimentally determined characteristics of a series of
 * symmetrical and cambered wings of rectangular plan form", 1955), Fig. 4: the faired summary
 * curves of (t/c)^(1/3) dC_L/d alpha (per deg) against K = (M^2 - 1) / (t/c)^(2/3) for
 * A (t/c)^(1/3) = 0.25, 0.5, 0.75 and 1.0, from the Ames wind-tunnel data on 22 rectangular wings
 * with NACA 63A0xx sections (A 0.5-6, t/c 0.02-0.10), M 0.6-1.1. Digitized at the grid of the
 * figure (reading uncertainty about 0.0003 per deg, 1-4 %).
 * <p>
 * The wings of the test are the report's own: aspect ratio A (two panels) and thickness ratio
 * t/c with A (t/c)^(1/3) between 0.25 and 1.0. Each is evaluated at the Mach numbers of the
 * digitized K values that lie between M 0.6 and the end of the figure (K = 1).
 */
public class TransonicFinLiftReport1253Test {

	/** K values at which Fig. 4 was read. */
	static final double[] FIG4_K = { -5.9, -4.1, -3.1, -2.1, -1.1, -0.9, -0.4, -0.1, 0.1, 0.4, 0.6, 0.9 };
	/** A (t/c)^(1/3) of the curves read. */
	static final double[] FIG4_AT = { 0.25, 0.5, 0.75, 1.0 };
	/** (t/c)^(1/3) dC_L/d alpha per deg, by curve then K. */
	static final double[][] FIG4 = {
			{ 0.0073, 0.0073, 0.0074, 0.0075, 0.0076, 0.0076, 0.0078, 0.0079, 0.0081, 0.0085, 0.0087, 0.0090 },
			{ 0.0129, 0.0133, 0.0136, 0.0140, 0.0144, 0.0144, 0.0150, 0.0151, 0.0154, 0.0159, 0.0161, 0.0163 },
			{ 0.0169, 0.0178, 0.0184, 0.0195, 0.0210, 0.0214, 0.0220, 0.0223, 0.0224, 0.0225, 0.0226, 0.0225 },
			{ 0.0202, 0.0214, 0.0226, 0.0250, 0.0273, 0.0276, 0.0280, 0.0279, 0.0278, 0.0276, 0.0274, 0.0270 } };

	/** Wings of the report (A, t/c) with A (t/c)^(1/3) in [0.25, 1.0]. */
	static final double[][] WINGS = { { 1, 0.02 }, { 1, 0.04 }, { 1, 0.06 }, { 1, 0.08 }, { 1, 0.10 },
			{ 1.5, 0.02 }, { 1.5, 0.04 }, { 2, 0.02 }, { 2, 0.04 }, { 2, 0.06 }, { 2, 0.08 }, { 2, 0.10 },
			{ 3, 0.02 } };

	@BeforeAll
	static void setup() {
		Application.setInjector(Guice.createInjector(new ServicesForTesting(), new PluginModule()));
	}

	/** Fig. 4 at K index k, interpolated linearly in A (t/c)^(1/3). */
	static double fig4(double at, int k) {
		for (int i = 0; i < FIG4_AT.length - 1; i++) {
			if (at <= FIG4_AT[i + 1] || i == FIG4_AT.length - 2) {
				double f = (at - FIG4_AT[i]) / (FIG4_AT[i + 1] - FIG4_AT[i]);
				return (1 - f) * FIG4[i][k] + f * FIG4[i + 1][k];
			}
		}
		throw new IllegalArgumentException();
	}

	/** Lift-curve slope per radian of the two-panel wing (A, t/c) at Mach m, from FinSetCalc. */
	static double wingSlope(double aspect, double tc, double mach) {
		double chord = 0.2;
		double span = aspect * chord / 2;
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.3, 0.02));
		BodyTube body = new BodyTube(1.0, 0.02, 0.001);
		stage.addChild(body);
		TrapezoidFinSet fins = new TrapezoidFinSet(2, chord, chord, 0.0, span);
		fins.setCrossSection(FinSet.CrossSection.AIRFOIL);
		fins.setThickness(tc * chord);
		body.addChild(fins);
		rocket.enableEvents();
		FinSetCalc calc = new FinSetCalc(fins);
		FlightConditions conditions = new FlightConditions(rocket.getSelectedConfiguration());
		conditions.setMach(mach);
		return calc.calculateFinCNa1(conditions, mach) * conditions.getRefArea() / (chord * span);
	}

	/** Mean and largest absolute error (%) over the wings and K values, and the table. */
	static double[] compare(StringBuilder sb, String ledgerRow) {
		double sum = 0;
		double worst = 0;
		int n = 0;
		for (double[] w : WINGS) {
			double a = w[0];
			double tc = w[1];
			double at = a * Math.cbrt(tc);
			sb.append(String.format(Locale.US, "A %.1f t/c %.2f A tau^1/3 %.3f%n", a, tc, at));
			for (int k = 0; k < FIG4_K.length; k++) {
				double m2 = 1 + FIG4_K[k] * Math.cbrt(tc * tc);
				if (m2 < 0.36) {
					continue;
				}
				double mach = Math.sqrt(m2);
				double data = fig4(at, k) * Math.toDegrees(1) / Math.cbrt(tc);
				double model = wingSlope(a, tc, mach);
				double err = 100 * (model / data - 1);
				if (ledgerRow != null) {
					ValidationLedger.point(ledgerRow, String.format(Locale.US, "A %.1f t/c %.2f M %.3f", a, tc, mach), model, data);
				}
				sum += Math.abs(err);
				worst = Math.max(worst, Math.abs(err));
				n++;
				sb.append(String.format(Locale.US, "  K %5.1f M %.3f data %.3f model %.3f %+6.1f%%%n", FIG4_K[k], mach,
						data, model, err));
			}
		}
		return new double[] { sum / n, worst };
	}

	/**
	 * With the transonic anchor (bridge to finite-panel linear theory at K = 2) the single-fin
	 * slope follows the correlation: measured mean error 7.9 % (gate 8.5 %), every point within
	 * 25 % (worst -22 %), and no worse on average than the bridge onto M 1.5 (7.8 %). Both
	 * bridges leave the same residual: near K = 0 the lowest aspect ratios (A (t/c)^(1/3) below
	 * 0.5) lie 10-20 % above slender-wing theory, pi A / 2, which both reach at M = 1, while the
	 * report finds slender-wing theory adequate there; at K = 0.9 the anchored bridge is 13-19 %
	 * above the thicker A = 2 wings, which the report's data put on a flat plateau through M 1.
	 * The Basic Finner range shots at M 1.06-1.38 (ADA636861) are reproduced better by the
	 * anchored bridge (StaticMarginValidationTest).
	 */
	@Test
	void singleFinSlopeFollowsTheReport1253Correlation() {
		StringBuilder sb = new StringBuilder();
		double[] anchored;
		double[] old;
		try {
			AblationConfig.transonicFinLiftAnchor = true;
			sb.append("Bridge to K = 2\n");
			ValidationLedger.begin("report1253-transonic-cla");
			anchored = compare(sb, "report1253-transonic-cla");
			AblationConfig.transonicFinLiftAnchor = false;
			sb.append("Bridge to M 1.5\n");
			old = compare(sb, null);
		} finally {
			AblationConfig.reset();
		}
		sb.append(String.format(Locale.US, "MAE %.2f %% (worst %.1f %%); bridge to M 1.5: MAE %.2f %% (worst %.1f %%)%n",
				anchored[0], anchored[1], old[0], old[1]));
		TestLog.println(sb);
		assertTrue(anchored[0] <= 8.5, "MAE " + anchored[0]);
		assertTrue(anchored[1] <= 25.0, "worst " + anchored[1]);
		assertTrue(anchored[0] <= old[0] + 0.5, "anchored " + anchored[0] + " vs " + old[0]);
	}
}
