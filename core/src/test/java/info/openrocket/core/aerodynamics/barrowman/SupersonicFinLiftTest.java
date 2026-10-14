package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.aerodynamics.AblationConfig;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.startup.Application;

/**
 * The finite-panel supersonic lift table and its use for the fin CNa.
 */
public class SupersonicFinLiftTest {

	@BeforeAll
	static void setup() {
		Application.setInjector(Guice.createInjector(new ServicesForTesting(), new PluginModule()));
	}

	/** Rectangular panels against Bonney's closed form, (4 / beta)(1 - 1 / (2 beta A)), between nodes. */
	@Test
	void rectangularPanelsFollowBonney() {
		for (double betaA : new double[] { 1.1, 1.6, 2.7, 4.4, 7.0, 13.0 }) {
			double exact = 1 - 1 / (2 * betaA);
			assertEquals(exact, SupersonicFinLift.betaCNaOver4(betaA, 0, 1), 0.01 * exact, "beta A " + betaA);
		}
	}

	/** Delta panels against Puckett &amp; Stewart, including the subsonic-leading-edge range. */
	@Test
	void deltaPanelsFollowPuckettAndStewart() {
		for (double m : new double[] { 0.3, 0.45, 0.65, 0.8, 1.3, 2.2 }) {
			double exact = FinSetCalc.subsonicLeadingEdgeLiftRatio(m);
			assertEquals(exact, SupersonicFinLift.betaCNaOver4(4 * m, 4, 0), 0.02, "m " + m);
		}
	}

	/** Slender-wing theory, CNa = pi A / 2 (R. T. Jones, NACA Report 835), as beta A goes to 0. */
	@Test
	void lowBetaAIsSlenderWingTheory() {
		for (double aTan : new double[] { 0, 1, 2.5 }) {
			for (double taper : new double[] { 0, 0.5, 1 }) {
				double betaA = 0.02;
				double ratio = SupersonicFinLift.betaCNaOver4(betaA, aTan, taper) / (Math.PI * betaA / 8);
				assertEquals(1.0, ratio, 0.01, "A tan " + aTan + " taper " + taper);
			}
		}
	}

	/**
	 * The interpolated table against fresh Mach-box solutions half-way between its nodes, over
	 * the range of ordinary fins: beta A 0.4-9, A tan(Lambda_LE) 0-3, taper 0.1-0.9.
	 */
	@Test
	@Tag("slow") // ~65 s of Mach-box solves; run with -Pslow
	void tableInterpolatesTheLinearTheory() {
		double worst = 0;
		String at = "";
		for (double betaA : new double[] { 0.4, 0.9, 1.4, 2.25, 3.25, 4.5, 7.0, 9.0 }) {
			for (double aTan : new double[] { 0.25, 1.25, 2.25 }) {
				for (double taper : new double[] { 0.1, 0.5, 0.9 }) {
					double table = SupersonicFinLift.betaCNaOver4(betaA, aTan, taper);
					double box = MachBoxWingLift.betaCNaOver4(betaA, aTan, taper, 120, 8, 120);
					double err = Math.abs(table / box - 1);
					if (err > worst) {
						worst = err;
						at = String.format("beta A %.2f A tan %.2f taper %.1f: table %.4f box %.4f", betaA, aTan, taper,
								table, box);
					}
				}
			}
		}
		assertTrue(worst < 0.05, "worst " + at);
	}

	/**
	 * Continuous in beta A: no step above 1 % (or 0.006, three times the slender-wing change per
	 * step) between points 0.005 apart.
	 */
	@Test
	void tableIsContinuous() {
		for (double aTan = 0; aTan <= 9; aTan += 0.37) {
			for (double taper = 0; taper <= 1.0; taper += 0.13) {
				double prev = SupersonicFinLift.betaCNaOver4(0.01, aTan, taper);
				for (double betaA = 0.015; betaA <= 25; betaA += 0.005) {
					double v = SupersonicFinLift.betaCNaOver4(betaA, aTan, taper);
					assertTrue(Math.abs(v - prev) <= Math.max(0.01 * Math.abs(v), 0.006),
							String.format("beta A %.2f A tan %.2f taper %.2f: %.4f -> %.4f", betaA, aTan, taper, prev, v));
					prev = v;
				}
			}
		}
	}

	/**
	 * With the finite-panel lift switched on, the fin CNa of a rectangular fin on a body follows
	 * Bonney's finite-panel value at supersonic Mach numbers (the fin's own geometry mapped onto
	 * the table), not the two-dimensional 4 / beta.
	 */
	@Test
	void rectangularFinCNaHasTipRelief() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.3, 0.05));
		BodyTube body = new BodyTube(1.0, 0.05, 0.001);
		stage.addChild(body);
		// Root = tip chord 0.2, span 0.1: A = 2 s^2 / S = 1
		TrapezoidFinSet fins = new TrapezoidFinSet(4, 0.2, 0.2, 0.0, 0.1);
		fins.setThickness(0.001);
		body.addChild(fins);
		rocket.enableEvents();
		FinSetCalc calc = new FinSetCalc(fins);
		FlightConditions conditions = new FlightConditions(rocket.getSelectedConfiguration());
		AblationConfig.finitePanelSupersonicLift = true;
		try {
			for (double m : new double[] { 1.6, 2.0, 3.0, 4.0 }) {
				conditions.setMach(m);
				double beta = Math.sqrt(m * m - 1);
				double perPanelArea = calc.calculateFinCNa1(conditions, m) * conditions.getRefArea() / (0.2 * 0.1);
				double bonney = 4 / beta * (1 - 1 / (2 * beta * 1.0));
				assertEquals(bonney, perPanelArea, 0.015 * bonney, "M " + m);
			}
		} finally {
			AblationConfig.reset();
		}
	}
}
