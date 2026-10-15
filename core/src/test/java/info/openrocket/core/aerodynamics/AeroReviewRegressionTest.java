package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.startup.Application;

/**
 * Focused regression tests for review fixes in the aerodynamic calculators.
 * Each test pins the corrected behaviour and fails on the code before these fixes.
 */
public class AeroReviewRegressionTest {

	@BeforeAll
	static void setup() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		Injector injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	private static FlightConditions conditions(FlightConfiguration config, double mach, double aoaDeg) {
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(mach);
		conditions.setAOA(Math.toRadians(aoaDeg));
		return conditions;
	}

	// ------------------------------------------------ slender-body pressure-drag shares

	/** Nose and three core tubes of 0.1, 0.2 and 0.3 m, slender enough for the slender-body term. */
	private static Rocket threeTubeRocket() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.12, 0.015));
		for (double length : new double[] { 0.1, 0.2, 0.3 }) {
			BodyTube tube = new BodyTube(length, 0.015, 0.001);
			tube.setName("Tube " + length);
			stage.addChild(tube);
		}
		rocket.enableEvents();
		return rocket;
	}

	/**
	 * The per-component share of the slender-body pressure drag is normalised by the summed
	 * cylinder length. Summed over an IdentityHashMap, the order (and so the last bit of
	 * 0.1 + 0.2 + 0.3) followed the identity hash codes, which change with every build of
	 * the design; the breakdown must be bit-identical from one build to the next.
	 */
	@Test
	public void slenderShareBreakdownIsReproducibleAcrossBuilds() {
		// The Fix C term is off by default since the 2026-10 drag audit; this checks its breakdown.
		AblationConfig.slenderBodyPressureDrag = true;
		try {
			checkSlenderShareBreakdown();
		} finally {
			AblationConfig.reset();
		}
	}

	private void checkSlenderShareBreakdown() {
		List<Double> reference = null;
		for (int build = 0; build < 25; build++) {
			Rocket rocket = threeTubeRocket();
			FlightConfiguration config = rocket.getSelectedConfiguration();
			Map<RocketComponent, AerodynamicForces> forces = new BarrowmanCalculator()
					.getForceAnalysis(config, conditions(config, 2.0, 0), new WarningSet());
			List<Double> shares = new ArrayList<>();
			for (Map.Entry<RocketComponent, AerodynamicForces> e : forces.entrySet()) {
				if (e.getKey() instanceof BodyTube) {
					shares.add(e.getValue().getPressureCD());
				}
			}
			assertEquals(3, shares.size());
			assertTrue(shares.get(2) > 0, "test premise: the slender-body term is active");
			if (reference == null) {
				reference = shares;
			} else {
				assertEquals(reference, shares, "breakdown differs between builds of the same design");
			}
		}
	}

	// ------------------------------------------------ DATCOM nose-cylinder lift

	private static AerodynamicForces noseForces(Rocket rocket, FlightConfiguration config, double mach) {
		Map<RocketComponent, AerodynamicForces> forces = new BarrowmanCalculator()
				.getForceAnalysis(config, conditions(config, mach, 0), new WarningSet());
		for (Map.Entry<RocketComponent, AerodynamicForces> e : forces.entrySet()) {
			if (e.getKey() instanceof NoseCone) {
				return e.getValue();
			}
		}
		throw new AssertionError("no nose");
	}

	/**
	 * The afterbody of the nose-cylinder chart is the cylinder of the active body: with the
	 * booster separated (or not flown), a sustainer behaves exactly like the same body built
	 * on its own, although getNextSymmetricComponent reaches into the booster.
	 */
	@Test
	public void noseAfterbodyEndsWithTheActiveStages() {
		Rocket twoStage = new Rocket();
		AxialStage sustainer = new AxialStage();
		twoStage.addChild(sustainer);
		sustainer.addChild(new NoseCone(Transition.Shape.OGIVE, 0.3, 0.05));
		sustainer.addChild(new BodyTube(0.4, 0.05, 0.001));
		AxialStage booster = new AxialStage();
		twoStage.addChild(booster);
		booster.addChild(new BodyTube(0.8, 0.05, 0.001));
		twoStage.enableEvents();
		FlightConfiguration sustainerOnly = twoStage.getSelectedConfiguration();
		sustainerOnly.setOnlyStage(0);

		Rocket single = new Rocket();
		AxialStage stage = new AxialStage();
		single.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.3, 0.05));
		stage.addChild(new BodyTube(0.4, 0.05, 0.001));
		single.enableEvents();

		AerodynamicForces staged = noseForces(twoStage, sustainerOnly, 2.0);
		AerodynamicForces alone = noseForces(single, single.getSelectedConfiguration(), 2.0);
		assertEquals(alone.getCP().getWeight(), staged.getCP().getWeight(), 1e-9 * alone.getCP().getWeight());
		assertEquals(alone.getCP().getX(), staged.getCP().getX(), 1e-9);

		// Both stages flying: the longer cylinder carries more lift
		FlightConfiguration both = twoStage.getSelectedConfiguration();
		both.setAllStages();
		assertTrue(noseForces(twoStage, both, 2.0).getCP().getWeight() > staged.getCP().getWeight() * 1.01);
	}

	/**
	 * OpenRocket's ogive with parameter 0 and parabolic nose with parameter 0 are cones; they
	 * take the cone-cylinder chart, so their supersonic lift equals that of the conical nose.
	 */
	@Test
	public void conicalOgiveAndParabolicNosesTakeTheConeChart() {
		double[] cone = null;
		for (Transition.Shape shape : new Transition.Shape[] { Transition.Shape.CONICAL, Transition.Shape.OGIVE,
				Transition.Shape.PARABOLIC }) {
			Rocket rocket = new Rocket();
			AxialStage stage = new AxialStage();
			rocket.addChild(stage);
			NoseCone nose = new NoseCone(shape, 0.25, 0.05);
			if (shape != Transition.Shape.CONICAL) {
				nose.setShapeParameter(0.0);
			}
			stage.addChild(nose);
			stage.addChild(new BodyTube(0.6, 0.05, 0.001));
			rocket.enableEvents();
			AerodynamicForces f = noseForces(rocket, rocket.getSelectedConfiguration(), 2.0);
			double[] values = { f.getCP().getWeight(), f.getCP().getX() };
			if (cone == null) {
				cone = values;
			} else {
				assertEquals(cone[0], values[0], 1e-3 * cone[0], shape + " CNa");
				assertEquals(cone[1], values[1], 1e-4, shape + " CP");
			}
		}

		// A tangent ogive keeps the ogive-cylinder chart
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.25, 0.05));
		stage.addChild(new BodyTube(0.6, 0.05, 0.001));
		rocket.enableEvents();
		AerodynamicForces ogive = noseForces(rocket, rocket.getSelectedConfiguration(), 2.0);
		assertTrue(Math.abs(ogive.getCP().getX() - cone[1]) > 1e-3, "test premise: the charts differ");
	}

	// ------------------------------------------------ base bound on steps and boattails

	/**
	 * An aft-facing step (here a 12.7 mm contracting transition, charged the base Cd on its
	 * annulus) cannot carry more base drag per unit area than vacuum on its face, the bound the
	 * true bases have: Devan-Ashwood exceeds it from M 4.41 (0.069 against 0.040 at M 6).
	 */
	@Test
	public void aftFacingStepBaseDragIsBoundedByVacuum() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.CONICAL, 0.5, 0.05));
		stage.addChild(new BodyTube(0.8, 0.05, 0.001));
		Transition step = new Transition();
		step.setLength(0.0127);
		step.setForeRadius(0.05);
		step.setAftRadius(0.04);
		step.setShapeType(Transition.Shape.CONICAL);
		stage.addChild(step);
		stage.addChild(new BodyTube(0.8, 0.04, 0.001));
		rocket.enableEvents();

		FlightConfiguration config = rocket.getSelectedConfiguration();
		for (double mach : new double[] { 5.0, 6.0, 8.0 }) {
			FlightConditions c = conditions(config, mach, 0);
			Map<RocketComponent, AerodynamicForces> forces = new BarrowmanCalculator().getForceAnalysis(config, c,
					new WarningSet());
			double annulus = Math.PI * (0.05 * 0.05 - 0.04 * 0.04) / c.getRefArea();
			double vacuum = 2.0 / (1.4 * mach * mach);
			double stepCd = forces.get(step).getPressureCD();
			assertTrue(stepCd > 0, "test premise: the step is charged base drag");
			assertTrue(stepCd <= vacuum * annulus * (1 + 1e-9),
					String.format("M %.0f: step Cd %.5f exceeds vacuum on its annulus %.5f", mach, stepCd,
							vacuum * annulus));
		}
	}
}
