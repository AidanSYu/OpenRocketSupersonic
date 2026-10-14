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
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.Coordinate;

/**
 * The body-flow Mach number a fin panel sees: the ShockGeometry surface Mach number carried out
 * along the Mach lines with the r^(-1/2) axisymmetric decay (Whitham 1952) and averaged over the
 * panel ({@link FinSetCalc#planformStationMach}).
 */
public class FinPlanformStationMachTest {

	@BeforeAll
	static void setup() {
		Application.setInjector(Guice.createInjector(new ServicesForTesting(), new PluginModule()));
	}

	/** A short rocket whose fins start half a caliber behind the shoulder of a conical nose. */
	private static TrapezoidFinSet finsBehindShoulder(double span) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.CONICAL, 0.15, 0.025));
		BodyTube body = new BodyTube(0.3, 0.025, 0.001);
		stage.addChild(body);
		TrapezoidFinSet fins = new TrapezoidFinSet(4, 0.06, 0.04, 0.02, span);
		fins.setThickness(0.002);
		fins.setAxialMethod(info.openrocket.core.rocketcomponent.position.AxialMethod.TOP);
		fins.setAxialOffset(0.025);
		body.addChild(fins);
		rocket.enableEvents();
		return fins;
	}

	private static double[] machs(TrapezoidFinSet fins, double mach) {
		FlightConditions conditions = new FlightConditions(fins.getRocket().getSelectedConfiguration());
		conditions.setMach(mach);
		ShockGeometry g = ShockGeometry.compute(fins.getRocket().getSelectedConfiguration(), conditions);
		FinSetCalc calc = new FinSetCalc(fins);
		calc.setShockGeometry(g);
		double rootLE = fins.toAbsolute(Coordinate.NUL)[0].getX();
		return new double[] { g.getConditionsAt(rootLE).localMach, calc.planformStationMach(mach) };
	}

	/**
	 * A panel of vanishing span sees the surface flow along its root, and a panel whose span is
	 * several body radii sees a value between that and freestream: the expanded layer behind the
	 * shoulder lies close to the body.
	 */
	@Test
	void spanCarriesThePanelOutOfTheBodyLayer() {
		for (double mach : new double[] { 1.5, 2.0, 3.0 }) {
			double[] tiny = machs(finsBehindShoulder(1e-4), mach);
			double[] wide = machs(finsBehindShoulder(0.1), mach);
			double rootDelta = tiny[0] - mach;
			assertTrue(Math.abs(rootDelta) > 0.02, "the shoulder disturbs the root flow at M " + mach);
			// Vanishing span: the chord average of the surface Mach along the root
			assertEquals(rootDelta, tiny[1] - mach, 0.5 * Math.abs(rootDelta), "tiny span at M " + mach);
			double wideDelta = wide[1] - mach;
			assertTrue(Math.abs(wideDelta) < 0.7 * Math.abs(tiny[1] - mach), "decays with span at M " + mach
					+ ": tiny " + tiny[1] + " wide " + wide[1]);
		}
	}

	/** No body flow at subsonic speed. */
	@Test
	void subsonicHasNoStationMach() {
		TrapezoidFinSet fins = finsBehindShoulder(0.05);
		FinSetCalc calc = new FinSetCalc(fins);
		assertTrue(Double.isNaN(calc.planformStationMach(0.8)));
	}
	/**
	 * Fins right behind a short conical nose: as Mach rises from 1.3 to 3 the Mach line from the
	 * nose tip, where the surface Mach number jumps from freestream to the cone value, sweeps back
	 * across the whole panel. The area of the panel ahead of it changes continuously, and so must
	 * the panel Mach number: its change per 0.002 of Mach may differ from the previous change by
	 * at most a quarter of the mean change over the sweep (a kink where a span band's chord meets
	 * the tip wave, never a step; measured 0.11 of it). With the 4 point samples per chord used
	 * before, the panel Mach number fell by up to 11 times the mean change in one step each time
	 * a sample crossed the tip wave (fuzz round 6, seeds 18024957, 18044400).
	 */
	@Test
	void panelMachIsContinuousWhileTheTipWaveSweepsThePanel() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.CONICAL, 0.05, 0.02));
		BodyTube body = new BodyTube(0.1, 0.02, 0.001);
		stage.addChild(body);
		TrapezoidFinSet fins = new TrapezoidFinSet(4, 0.08, 0.03, 0.03, 0.06);
		fins.setThickness(0.002);
		fins.setAxialMethod(info.openrocket.core.rocketcomponent.position.AxialMethod.TOP);
		fins.setAxialOffset(0.0);
		body.addChild(fins);
		rocket.enableEvents();
		FinSetCalc calc = new FinSetCalc(fins);
		double[] panel = new double[851];
		for (int i = 0; i < panel.length; i++) {
			double mach = 1.3 + 0.002 * i;
			FlightConditions conditions = new FlightConditions(rocket.getSelectedConfiguration());
			conditions.setMach(mach);
			calc.setShockGeometry(ShockGeometry.compute(rocket.getSelectedConfiguration(), conditions));
			panel[i] = calc.planformStationMach(mach);
		}
		double meanStep = Math.abs(panel[panel.length - 1] - panel[0]) / (panel.length - 1);
		double worst = 0;
		for (int i = 2; i < panel.length; i++) {
			double d1 = panel[i - 1] - panel[i - 2];
			double d2 = panel[i] - panel[i - 1];
			worst = Math.max(worst, Math.abs(d2 - d1));
		}
		assertTrue(worst < 0.25 * meanStep,
				"largest change of the panel-Mach step between neighbours " + worst + ", mean step " + meanStep);
	}
}
