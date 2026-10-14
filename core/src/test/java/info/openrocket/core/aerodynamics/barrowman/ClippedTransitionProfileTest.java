package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Map;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.startup.Application;

/**
 * The aerodynamic profile of a clipped transition ({@link SymmetricComponentCalc#exactClipLength}):
 * Transition solves its clip length only to 0.1 mm, which puts its profile off the fore radius
 * by up to 0.1 mm times the (steep) slope there, while the shock-expansion strips start 1e-4
 * lengths behind the fore end.
 */
public class ClippedTransitionProfileTest {

	@BeforeAll
	static void setup() {
		Application.setInjector(Guice.createInjector(new ServicesForTesting(), new PluginModule()));
	}

	/** The re-clipped profile passes through the fore radius to rounding, for every clippable shape. */
	@Test
	void exactClipPassesThroughTheForeRadius() {
		Object[][] shapes = { { Transition.Shape.ELLIPSOID, 0.0 }, { Transition.Shape.POWER, 0.5 },
				{ Transition.Shape.POWER, 0.2 }, { Transition.Shape.HAACK, 0.0 }, { Transition.Shape.HAACK, 1.0 / 3 } };
		for (Object[] s : shapes) {
			Transition.Shape shape = (Transition.Shape) s[0];
			double param = (Double) s[1];
			for (double ratio : new double[] { 0.05, 0.11, 0.3, 0.6, 0.9 }) {
				for (double length : new double[] { 0.0242, 0.1, 0.8 }) {
					double r2 = 0.0688;
					double r1 = ratio * r2;
					double c = SymmetricComponentCalc.exactClipLength(shape, param, r1, r2, length);
					double r0 = shape.getRadius(c, r2, c + length, param);
					assertEquals(r1, r0, 1e-12 * r2, shape + " " + param + " r1/r2 " + ratio + " L " + length);
				}
			}
		}
	}

	/**
	 * A blunt clipped ellipsoid nose (fore radius 0.11 of the aft, fineness 1.76; fuzz round 6,
	 * seed 13045112, a 14 mm rocket): the supersonic pressure drag changes by under 1 % per 0.01
	 * of Mach over M 1.5-8. With Transition's profile the first strip dipped below the fore
	 * radius, the shock-expansion march started from the undisturbed stream there, and the drag
	 * stepped by 27 % in 0.01 of Mach at M 4.25.
	 */
	@Test
	void bluntClippedNoseDragIsContinuousInMach() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		Transition nose = new Transition();
		nose.setShapeType(Transition.Shape.ELLIPSOID);
		nose.setForeRadiusAutomatic(false);
		nose.setAftRadiusAutomatic(false);
		nose.setForeRadius(0.0007607);
		nose.setAftRadius(0.006881);
		nose.setLength(0.024229);
		stage.addChild(nose);
		stage.addChild(new BodyTube(0.05, 0.006881, 0.0005));
		rocket.enableEvents();
		FlightConfiguration config = rocket.getSelectedConfiguration();
		assertTrue(nose.isClipped());
		double previous = Double.NaN;
		double worst = 0;
		double worstMach = 0;
		for (int i = 0; i <= 650; i++) {
			double mach = 1.5 + 0.01 * i;
			FlightConditions conditions = new FlightConditions(config);
			conditions.setMach(mach);
			Map<RocketComponent, AerodynamicForces> forces = new BarrowmanCalculator().getForceAnalysis(config,
					conditions, new WarningSet());
			double cd = forces.get(nose).getPressureCD();
			if (!Double.isNaN(previous)) {
				double step = Math.abs(cd - previous) / Math.max(cd, previous);
				if (step > worst) {
					worst = step;
					worstMach = mach;
				}
			}
			previous = cd;
		}
		assertTrue(worst < 0.01, "pressure CD step " + worst + " at M " + worstMach);
	}
}
