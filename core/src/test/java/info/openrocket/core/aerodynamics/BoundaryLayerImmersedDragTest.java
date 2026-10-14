package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Locale;
import java.util.Map;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.models.atmosphere.ExtendedISAModel;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.TestLog;

/**
 * Forward-facing faces (steps, shoulders, flares) immersed in the forebody boundary layer, and
 * the vacuum bound on base drag.
 */
public class BoundaryLayerImmersedDragTest {

	@BeforeAll
	static void setup() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		Injector injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	/** Ogive nose and a long cylinder, then a second cylinder {@code step} larger in radius. */
	private static Rocket steppedBody(double radius, double step, boolean asShoulder) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 0.30, radius);
		stage.addChild(nose);
		stage.addChild(new BodyTube(1.0, radius, 0.001));
		if (asShoulder) {
			Transition shoulder = new Transition();
			shoulder.setShapeType(Transition.Shape.CONICAL);
			shoulder.setForeRadiusAutomatic(false);
			shoulder.setAftRadiusAutomatic(false);
			shoulder.setForeRadius(radius);
			shoulder.setAftRadius(radius + step);
			shoulder.setLength(step / Math.tan(Math.toRadians(27)));
			shoulder.setName("Shoulder");
			stage.addChild(shoulder);
		}
		BodyTube aft = new BodyTube(0.3, radius + step, 0.001);
		aft.setName("Aft");
		stage.addChild(aft);
		rocket.enableEvents();
		return rocket;
	}

	private static FlightConditions conditions(FlightConfiguration config, double mach, double altitude) {
		FlightConditions conditions = new FlightConditions(config);
		conditions.setAtmosphericConditions(new ExtendedISAModel().getConditions(altitude));
		conditions.setMach(mach);
		conditions.setAOA(0);
		return conditions;
	}

	private static double pressureCD(Rocket rocket, String name, double mach) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		FlightConditions conditions = conditions(config, mach, 0);
		Map<RocketComponent, AerodynamicForces> forces = new BarrowmanCalculator().getForceAnalysis(config,
				conditions, new WarningSet());
		for (Map.Entry<RocketComponent, AerodynamicForces> e : forces.entrySet()) {
			if (name.equals(e.getKey().getName())) {
				return e.getValue().getPressureCD() * conditions.getRefArea();
			}
		}
		throw new AssertionError("no component " + name);
	}

	/**
	 * Hoerner, "Fluid-Dynamic Drag" (1965), p. 20-14: forward-facing steps lower than a tenth of the
	 * boundary layer carry face pressure coefficients of 0.14 (Fig. 34, M 2, h = 0.02 in) to 0.75
	 * (Fig. 35, free flight near M 1.5, lap joints 0.064 in high), not the stagnation value (about
	 * 1.4 at M 2) of a step in the free stream.
	 */
	@Test
	void stepLowerThanBoundaryLayerCarriesHoernerFacePressure() {
		double radius = 0.0254;
		double step = 0.02 * 0.0254;
		Rocket rocket = steppedBody(radius, step, false);
		double faceArea = Math.PI * (Math.pow(radius + step, 2) - radius * radius);
		for (double mach : new double[] { 1.6, 2.0 }) {
			double faceCd = pressureCD(rocket, "Aft", mach) / faceArea;
			TestLog.printf(Locale.US, "step h=0.02 in at M %.1f: face Cd %.3f%n", mach, faceCd);
			assertTrue(faceCd >= 0.14 && faceCd <= 0.75, String.format(Locale.US,
					"step face Cd at M %.1f = %.3f, outside Hoerner's 0.14-0.75", mach, faceCd));
		}
	}

	/** A shoulder deep in the boundary layer keeps a fraction of its inviscid supersonic drag. */
	@Test
	void shoulderInBoundaryLayerIsBelowInviscidValue() {
		double radius = 0.0508;
		Rocket small = steppedBody(radius, 0.003, true);
		Rocket tall = steppedBody(radius, 0.15, true);
		double mach = 2.0;
		double smallCd = pressureCD(small, "Shoulder", mach) / (Math.PI * (Math.pow(radius + 0.003, 2) - radius * radius));
		double tallCd = pressureCD(tall, "Shoulder", mach) / (Math.PI * (Math.pow(radius + 0.15, 2) - radius * radius));
		TestLog.printf(Locale.US, "27 deg shoulder at M 2: 3 mm high Cd %.3f, 150 mm high Cd %.3f%n", smallCd, tallCd);
		// Taylor-Maccoll 27 deg cone at M 2: Cp = 0.56. A face taller than the boundary layer keeps
		// nearly all of it; one at a tenth of its thickness about a third.
		assertTrue(tallCd > 0.8 * 0.56, "tall flare Cd " + tallCd);
		assertTrue(smallCd < 0.5 * tallCd, "shoulder Cd " + smallCd + " vs tall flare " + tallCd);
		assertTrue(smallCd > 0.1 * tallCd, "shoulder Cd " + smallCd + " vs tall flare " + tallCd);
	}

	/** Below the supersonic hand-over the face drag is upstream OpenRocket's (subsonic parity). */
	@Test
	void subsonicFaceDragIsUnchanged() {
		FlightConditions conditions = conditions(new Rocket().getSelectedConfiguration(), 0.8, 0);
		double cd = BarrowmanDragCalculator.immersedFaceCD((m, t) -> BarrowmanDragCalculator.calculateStagnationCD(m),
				0.05, 0.051, 2.0, 0.8, 288.15, conditions);
		assertEquals(BarrowmanDragCalculator.calculateStagnationCD(0.8), cd, 1e-12);
	}

	/** The 1/7-power profile has theta/delta = 7/72 incompressibly, falling with Mach (hot wall). */
	@Test
	void momentumThicknessRatioOfProfile() {
		assertEquals(7.0 / 72.0, BarrowmanDragCalculator.momentumThicknessRatio(0), 1e-4);
		assertTrue(BarrowmanDragCalculator.momentumThicknessRatio(3) < BarrowmanDragCalculator.momentumThicknessRatio(1));
	}

	/** A face far taller than the boundary layer keeps its inviscid drag. */
	@Test
	void tallFaceKeepsInviscidDrag() {
		double cd = BarrowmanDragCalculator.boundaryLayerImmersedCd((m, t) -> 1.0, 0.05, 0.25, 0.001, 2.0, 220);
		assertEquals(1.0, cd, 0.02);
	}

	/**
	 * The base pressure cannot fall below vacuum, so the base drag on the base area is at most
	 * 2 / (gamma M^2) (Hoerner 1965, p. 16-6). Devan-Ashwood's constant A times the finned-body
	 * factor exceeded it above about M 4.
	 */
	@Test
	void baseDragBoundedByVacuum() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.CONICAL, 0.8, 0.083));
		BodyTube body = new BodyTube(2.7, 0.083, 0.002);
		body.setName("Body");
		stage.addChild(body);
		TrapezoidFinSet fins = new TrapezoidFinSet(4, 0.46, 0.12, 0.34, 0.25);
		fins.setThickness(0.006);
		body.addChild(fins);
		rocket.enableEvents();

		FlightConfiguration config = rocket.getSelectedConfiguration();
		double baseArea = Math.PI * 0.083 * 0.083;
		for (double mach : new double[] { 5.0, 6.0, 8.0 }) {
			FlightConditions conditions = conditions(config, mach, 25_000);
			conditions.setThrustLevel(0);
			Map<RocketComponent, AerodynamicForces> forces = new BarrowmanCalculator().getForceAnalysis(config,
					conditions, new WarningSet());
			double baseCd = forces.get(body).getBaseCD() * conditions.getRefArea() / baseArea;
			double vacuum = 2.0 / (1.4 * mach * mach);
			TestLog.printf(Locale.US, "base Cd at M %.0f: %.4f (vacuum %.4f)%n", mach, baseCd, vacuum);
			assertTrue(baseCd > 0 && baseCd <= vacuum * (1 + 1e-9), String.format(Locale.US,
					"base Cd at M %.0f = %.4f exceeds the vacuum value %.4f", mach, baseCd, vacuum));
		}
	}
}
