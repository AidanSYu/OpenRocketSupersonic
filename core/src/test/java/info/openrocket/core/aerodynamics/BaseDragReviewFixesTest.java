package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Map;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;
import com.google.inject.Injector;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.InstanceContext;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.startup.Application;

/**
 * Base-drag regressions from the release-fix review: one boattail model for
 * both topologies (D3), the boundary-layer factor applied to the turbulent part
 * only (D11), the production base-drag path matching its test wrapper, and the
 * plume base tied to the aft-most core component (D6).
 */
public class BaseDragReviewFixesTest {

	@BeforeAll
	static void setup() {
		Injector injector = Guice.createInjector(new ServicesForTesting(), new PluginModule());
		Application.setInjector(injector);
	}

	private static FlightConditions conditions(FlightConfiguration config, double mach) {
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(mach);
		conditions.setAOA(0);
		return conditions;
	}

	private static Map<RocketComponent, AerodynamicForces> analysis(Rocket rocket, FlightConditions conditions) {
		BarrowmanCalculator calc = new BarrowmanCalculator();
		return calc.getForceAnalysis(rocket.getSelectedConfiguration(), conditions, new WarningSet());
	}

	private static double totalBaseCD(Map<RocketComponent, AerodynamicForces> forces) {
		double sum = 0;
		for (Map.Entry<RocketComponent, AerodynamicForces> e : forces.entrySet()) {
			if (e.getKey() instanceof Rocket || e.getKey() instanceof AxialStage) {
				continue;
			}
			sum += e.getValue().getBaseCD();
		}
		return sum;
	}

	/** Nose, body, conical 8 deg boattail 0.027 -> 0.020, optional tail tube (length <= 0: none). */
	private static Rocket boattailRocket(double tailLength) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.20, 0.027));
		stage.addChild(new BodyTube(0.90, 0.027, 0.001));
		Transition boattail = new Transition();
		boattail.setShapeType(Transition.Shape.CONICAL);
		boattail.setForeRadius(0.027);
		boattail.setAftRadius(0.020);
		boattail.setLength(0.05);
		stage.addChild(boattail);
		if (tailLength > 0) {
			stage.addChild(new BodyTube(tailLength, 0.020, 0.001));
		}
		rocket.enableEvents();
		rocket.getSelectedConfiguration().setAllStages();
		return rocket;
	}

	@Test
	public void boattailBaseDragIsContinuousAsTailTubeVanishes() {
		for (double mach : new double[] { 0.5, 1.2, 2.0 }) {
			Rocket bare = boattailRocket(0);
			Rocket tailed = boattailRocket(1e-5);
			double bareBase = totalBaseCD(analysis(bare, conditions(bare.getSelectedConfiguration(), mach)));
			double tailedBase = totalBaseCD(analysis(tailed, conditions(tailed.getSelectedConfiguration(), mach)));
			// Before the fix the 10 micron tail tube cut base drag by 35-38 %.
			assertEquals(bareBase, tailedBase, 1e-3 * bareBase,
					"base CD with and without a vanishing tail tube at M" + mach);
		}
	}

	/** Nose and a plain body tube; the tube's base is the only base. */
	private static Rocket plainRocket(boolean perfectFinish) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.15, 0.025));
		stage.addChild(new BodyTube(0.60, 0.025, 0.001));
		rocket.setPerfectFinish(perfectFinish);
		rocket.enableEvents();
		rocket.getSelectedConfiguration().setAllStages();
		return rocket;
	}

	private static BodyTube tube(Rocket rocket) {
		for (RocketComponent c : rocket) {
			if (c instanceof BodyTube) {
				return (BodyTube) c;
			}
		}
		return null;
	}

	@Test
	public void productionBaseDragUsesTheWrapperBoundaryLayerFactor() {
		Rocket rocket = plainRocket(false);
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BodyTube body = tube(rocket);
		ArrayList<InstanceContext> ctx = config.getActiveInstances().get(body);
		assertNotNull(ctx);
		for (double mach : new double[] { 1.2, 2.0, 3.0 }) {
			FlightConditions cond = conditions(config, mach);
			double expected = BarrowmanDragCalculator.calculateBaseCD(mach)
					* BarrowmanDragCalculator.calculateThickBLBaseMultiplier(body, ctx, config, cond)
					* Math.PI * body.getAftRadius() * body.getAftRadius() / cond.getRefArea();
			double actual = analysis(rocket, cond).get(body).getBaseCD();
			assertEquals(expected, actual, 1e-12 * expected, "production base CD at M" + mach);
		}
	}

	@Test
	public void boundaryLayerFactorScalesOnlyTheTurbulentPart() {
		Rocket rocket = plainRocket(true);
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BodyTube body = tube(rocket);
		ArrayList<InstanceContext> ctx = config.getActiveInstances().get(body);
		double mach = 2.0;
		FlightConditions cond = conditions(config, mach);
		double velocity = cond.getVelocity();
		double nu = cond.getAtmosphericConditions().getKinematicViscosity();
		double length = config.getLengthAerodynamic();
		double fLam = BarrowmanDragCalculator.laminarFraction(mach, length, velocity, nu);
		assertTrue(fLam > 0.01, "test needs an active laminar blend, fLam = " + fLam);
		double baseLam = ChapmanKorstBaseDrag.blendedLaminarBaseDrag(mach, velocity * length / nu);
		double baseTurb = BarrowmanDragCalculator.calculateBaseCD(mach);
		double bl = BarrowmanDragCalculator.calculateThickBLBaseMultiplier(body, ctx, config, cond);
		assertTrue(bl < 0.999, "test needs a boundary-layer reduction, factor = " + bl);
		double area = Math.PI * body.getAftRadius() * body.getAftRadius() / cond.getRefArea();
		double expected = (fLam * baseLam + (1 - fLam) * baseTurb * bl) * area;
		double actual = analysis(rocket, cond).get(body).getBaseCD();
		assertEquals(expected, actual, 1e-12 * expected);
	}

	/** Wide payload tube over a narrower booster tube; the booster is CD-overridden. */
	@Test
	public void noPlumeReductionWhenAftMostCoreComponentExposesNoBase() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.25, 0.05));
		BodyTube payload = new BodyTube(0.40, 0.05, 0.001);
		stage.addChild(payload);
		BodyTube booster = new BodyTube(0.60, 0.03, 0.001);
		booster.setCDOverridden(true);
		booster.setOverrideCD(0.1);
		stage.addChild(booster);
		rocket.enableEvents();
		rocket.getSelectedConfiguration().setAllStages();
		FlightConfiguration config = rocket.getSelectedConfiguration();

		FlightConditions coast = conditions(config, 1.5);
		FlightConditions burn = conditions(config, 1.5);
		burn.setThrustLevel(1.0);
		burn.setNozzleAreaRatio(0.5);
		double coastStep = analysis(rocket, coast).get(payload).getBaseCD();
		double burnStep = analysis(rocket, burn).get(payload).getBaseCD();
		assertTrue(coastStep > 0, "payload shoulder must expose a base");
		// The plume fills the booster base, not the payload-to-booster shoulder.
		assertEquals(coastStep, burnStep, 1e-12);
	}
}
