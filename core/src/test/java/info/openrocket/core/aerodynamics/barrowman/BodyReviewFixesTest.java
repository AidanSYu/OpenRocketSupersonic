package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.RailButton;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.startup.Application;

/**
 * Body-model regressions from the pre-release review: clipped transition profiles (B3/B10),
 * ogive pressure drag continuous in the shape parameter (B2) and the rail-button supersonic
 * reference area (B7).
 */
public class BodyReviewFixesTest {

	private static final double R = 0.025;

	@BeforeAll
	public static void setup() {
		Application.setInjector(Guice.createInjector(new ServicesForTesting(), new PluginModule()));
	}

	private static FlightConditions conditions(Rocket rocket, double mach) {
		FlightConditions c = new FlightConditions(rocket.getSelectedConfiguration());
		c.setMach(mach);
		c.setAOA(0);
		return c;
	}

	private static double pressureCD(RocketComponentCalc calc, FlightConditions c) {
		double mach = c.getMach();
		return calc.calculatePressureCD(c, BarrowmanCalculator.calculateStagnationCD(mach),
				BarrowmanCalculator.calculateBaseCD(mach), new WarningSet());
	}

	/** Ellipsoid shoulder r 0.025 -> 0.05 over one radius, between two tubes. */
	private static Transition shoulder(boolean clipped) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		rocket.enableEvents();
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.15, R));
		stage.addChild(new BodyTube(0.30, R));
		Transition flare = new Transition();
		flare.setShapeType(Transition.Shape.ELLIPSOID);
		flare.setForeRadius(R);
		flare.setAftRadius(2 * R);
		flare.setLength(2 * R);
		flare.setClipped(clipped);
		stage.addChild(flare);
		stage.addChild(new BodyTube(0.30, 2 * R));
		return flare;
	}

	@Test
	public void clippedTransitionUsesItsRealProfile() {
		// Build the unclipped curve first: before the fix the clipped shoulder had the same
		// cache key and was served the unclipped (blunter) curve.
		Transition unclipped = shoulder(false);
		Transition clipped = shoulder(true);
		double mach = 8.0;
		double cdUnclipped = pressureCD(new SymmetricComponentCalc(unclipped), conditions((Rocket) unclipped.getRoot(), mach));
		double cdClipped = pressureCD(new SymmetricComponentCalc(clipped), conditions((Rocket) clipped.getRoot(), mach));
		// Newtonian geometric integral: 0.409 unclipped vs 0.322 clipped (about 21 % lower)
		assertTrue(cdClipped < 0.9 * cdUnclipped,
				"clipped shoulder Cd " + cdClipped + " vs unclipped " + cdUnclipped);
	}

	private static double ogiveNoseCd(double param, double mach) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		rocket.enableEvents();
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 6 * R, R);
		nose.setShapeParameter(param);
		stage.addChild(nose);
		stage.addChild(new BodyTube(0.5, R));
		FlightConditions c = conditions(rocket, mach);
		return pressureCD(new SymmetricComponentCalc(nose), c) * c.getRefArea() / (Math.PI * R * R);
	}

	@Test
	public void ogivePressureDragIsContinuousInTheShapeParameter() {
		// Steps of 0.005 in param (each a separate cached curve, so the scan stays short)
		for (double mach : new double[] { 1.0, 1.1, 1.2, 1.4 }) {
			double prev = ogiveNoseCd(0.70, mach);
			for (int i = 141; i <= 200; i++) {
				double cd = ogiveNoseCd(i / 200.0, mach);
				// Before the fix Cd jumped from about 0.002 (param 0.995) to 0.024-0.100 (param 1).
				assertTrue(Math.abs(cd - prev) < 0.006,
						"ogive Cd step at param " + i / 200.0 + ", M" + mach + ": " + prev + " -> " + cd);
				prev = cd;
			}
		}
	}

	private static double buttonCD(double innerDiameter, double mach) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		rocket.enableEvents();
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.15, R));
		BodyTube body = new BodyTube(0.5, R);
		stage.addChild(body);
		RailButton button = new RailButton(0.010, 0.008);
		button.setInnerDiameter(innerDiameter);
		body.addChild(button);
		return pressureCD(new RailButtonCalc(button), conditions(rocket, mach));
	}

	@Test
	public void railButtonWaveDragUsesTheNotchedFrontalArea() {
		double notched = buttonCD(0.006, 2.0);
		double plain = buttonCD(0.010, 2.0);
		// Before the fix the supersonic branch charged the full h x D, notch included.
		assertTrue(notched < plain, "notched button " + notched + " vs no notch " + plain);
	}
}
