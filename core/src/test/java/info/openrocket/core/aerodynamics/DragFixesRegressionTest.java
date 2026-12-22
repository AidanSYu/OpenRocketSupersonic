package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Map;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.aerodynamics.barrowman.SymmetricComponentCalc;
import info.openrocket.core.aerodynamics.shocks.NormalShockRelations;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.InstanceContext;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.PodSet;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.TestRockets;

/**
 * Focused regression tests for the drag fixes in
 * {@link BarrowmanDragCalculator} (items D1-D12). Each test pins the corrected
 * behaviour and would have failed on the previous implementation.
 */
public class DragFixesRegressionTest {

	private static final double T_SL = 288.15;

	@BeforeAll
	static void setup() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		Injector injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	// ---------------------------------------------------------------- helpers

	private static FlightConditions conditions(FlightConfiguration config, double mach, double aoaDeg) {
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(mach);
		conditions.setAOA(Math.toRadians(aoaDeg));
		return conditions;
	}

	/** Nose, body tube and four fins at the aft end of the body tube. */
	private static Rocket finnedRocket(FinSet.CrossSection crossSection, int finCount) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.15, 0.025));
		BodyTube body = new BodyTube(0.60, 0.025, 0.001);
		stage.addChild(body);
		TrapezoidFinSet fins = new TrapezoidFinSet(finCount, 0.08, 0.04, 0.03, 0.05);
		fins.setThickness(0.003);
		fins.setCrossSection(crossSection);
		fins.setAxialMethod(AxialMethod.BOTTOM);
		fins.setAxialOffset(0.0);
		body.addChild(fins);
		return ready(rocket);
	}

	private static Rocket ready(Rocket rocket) {
		rocket.enableEvents();
		rocket.getSelectedConfiguration().setAllStages();
		return rocket;
	}

	private static <T extends RocketComponent> T find(Rocket rocket, Class<T> type) {
		for (RocketComponent c : rocket) {
			if (type.isInstance(c)) {
				return type.cast(c);
			}
		}
		return null;
	}

	// ---- reference Van Driest II (Hopkins, NASA TN D-6945), written out by hand

	private static double karmanSchoenherrAverage(double re) {
		double cf = 0.455 / Math.pow(Math.log10(re), 2.58);
		for (int i = 0; i < 100; i++) {
			double s = Math.sqrt(cf);
			double r = 0.242 / s - Math.log10(re * cf);
			double d = -0.121 / (cf * s) - 1.0 / (cf * Math.log(10));
			cf -= r / d;
		}
		return cf;
	}

	private static double referenceVanDriestIIAverage(double mach, double re, double te) {
		double r = 0.88;
		double m = 0.2 * mach * mach;
		double f = 1.0 + r * m;                     // adiabatic wall Tw/Te
		double a = Math.sqrt(r * m / f);
		double b = (1.0 + r * m - f) / f;
		double disc = Math.sqrt(4 * a * a + b * b);
		double fc = r * m / Math.pow(Math.asin((2 * a * a - b) / disc) + Math.asin(b / disc), 2);
		double tw = te * f;
		double s = 110.4;
		double fTheta = Math.pow(te / tw, 1.5) * (tw + s) / (te + s);   // mu_e / mu_w
		return karmanSchoenherrAverage(fTheta / fc * re) / fc;
	}

	// ---------------------------------------------------------------- D1

	@Test
	public void d1TotalDragHasNoLiftInducedTerm() {
		Rocket rocket = TestRockets.makeEstesAlphaIII();
		FlightConfiguration config = rocket.getSelectedConfiguration();
		AerodynamicForces f = new BarrowmanCalculator().getAerodynamicForces(config,
				conditions(config, 0.3, 8.0), new WarningSet());
		double sum = f.getFrictionCD() + f.getPressureCD() + f.getBaseCD() + f.getOverrideCD();
		assertEquals(sum, f.getCD(), 1e-12,
				"CD must equal the sum of its terms; CN*sin(alpha) is already in the body-axis force split");
	}

	// ---------------------------------------------------------------- D2

	@Test
	public void d2VanDriestReturnsAverageCfWithSutherlandFtheta() {
		for (double mach : new double[] { 1.2, 2.0, 3.0, 5.0 }) {
			double expected = referenceVanDriestIIAverage(mach, 1.0e7, 222.0);
			assertEquals(expected, BarrowmanDragCalculator.vanDriestIICf(mach, 1.0e7, 222.0),
					expected * 1e-9, "Van Driest II average CF at M" + mach);
		}
	}

	@Test
	public void d2NoFrictionDipThroughTransonicBlend() {
		double re = 2.0e7;
		double cf09 = BarrowmanDragCalculator.frictionCoefficient(false, 0.9, re, T_SL);
		double cf11 = BarrowmanDragCalculator.frictionCoefficient(false, 1.1, re, T_SL);
		// Van Driest II average Cf changes by only a few percent between M0.9 and 1.1.
		assertEquals(1.0, cf11 / cf09, 0.05, "Cf(1.1)/Cf(0.9)");
		double prev = BarrowmanDragCalculator.frictionCoefficient(false, 0.8, re, T_SL);
		double maxStep = 0;
		double prevSlope = Double.NaN;
		double maxSlopeJump = 0;
		for (int i = 1; i <= 400; i++) {
			double m = 0.8 + i * 0.001;
			double cf = BarrowmanDragCalculator.frictionCoefficient(false, m, re, T_SL);
			double slope = (cf - prev) / 0.001;
			maxStep = Math.max(maxStep, Math.abs(cf - prev));
			if (!Double.isNaN(prevSlope)) {
				maxSlopeJump = Math.max(maxSlopeJump, Math.abs(slope - prevSlope));
			}
			prevSlope = slope;
			prev = cf;
		}
		assertTrue(maxStep < 2e-6, "Cf step per 0.001 Mach = " + maxStep);
		assertTrue(maxSlopeJump < 2e-4, "Cf slope jump (C1) = " + maxSlopeJump);
	}

	@Test
	public void d2PerfectFinishKeepsLaminarRunThroughMachOne() {
		double re = 4.0e6;   // laminar run is a large fraction of the length
		double subsonic = BarrowmanDragCalculator.frictionCoefficient(true, 0.85, re, T_SL);
		double supersonic = BarrowmanDragCalculator.frictionCoefficient(true, 1.2, re, T_SL);
		double turbulent = BarrowmanDragCalculator.vanDriestIICf(1.2, re, T_SL);
		assertTrue(supersonic < 0.75 * turbulent,
				"perfect finish must keep its laminar benefit above M1.1: " + supersonic + " vs " + turbulent);
		assertEquals(1.0, supersonic / subsonic, 0.15, "perfect-finish Cf continuous through M1");
		double prev = subsonic;
		for (int i = 1; i <= 350; i++) {
			double m = 0.85 + i * 0.001;
			double cf = BarrowmanDragCalculator.frictionCoefficient(true, m, re, T_SL);
			assertTrue(Math.abs(cf - prev) < 5e-6, "perfect-finish Cf step at M" + m);
			prev = cf;
		}
	}

	@Test
	public void d2RoughnessUsesSameCompressibilityTreatment() {
		// Goddard (1959): fully-rough Cf / Cf_inc = Te/Taw with the VD2 recovery factor.
		double m = 2.0;
		assertEquals(1.0 / (1.0 + 0.88 * 0.2 * m * m), BarrowmanDragCalculator.calculateRoughnessCorrection(m),
				1e-12);
		// C1 at both ends of the blend.
		double h = 1e-5;
		for (double edge : new double[] { 0.9, 1.1 }) {
			double left = (BarrowmanDragCalculator.calculateRoughnessCorrection(edge)
					- BarrowmanDragCalculator.calculateRoughnessCorrection(edge - h)) / h;
			double right = (BarrowmanDragCalculator.calculateRoughnessCorrection(edge + h)
					- BarrowmanDragCalculator.calculateRoughnessCorrection(edge)) / h;
			assertEquals(left, right, 1e-3, "roughness factor slope at M" + edge);
		}
	}

	// ---------------------------------------------------------------- D3

	private static Rocket reducerRocket(double reducerAngleDeg, double boosterLength) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.25, 0.05));
		stage.addChild(new BodyTube(0.40, 0.05, 0.001));
		Transition reducer = new Transition();
		reducer.setShapeType(Transition.Shape.CONICAL);
		reducer.setForeRadius(0.05);
		reducer.setAftRadius(0.03);
		reducer.setLength(0.02 / Math.tan(Math.toRadians(reducerAngleDeg)));
		stage.addChild(reducer);
		stage.addChild(new BodyTube(boosterLength, 0.03, 0.001));
		return ready(rocket);
	}

	private static BodyTube lastTube(Rocket rocket) {
		BodyTube last = null;
		for (RocketComponent c : rocket) {
			if (c instanceof BodyTube) {
				last = (BodyTube) c;
			}
		}
		return last;
	}

	@Test
	public void d3ReducerFarUpstreamGivesNoBaseReduction() {
		// Payload section wider than the booster: the reducer sits 10 calibers ahead of the base.
		Rocket rocket = reducerRocket(8.0, 0.60);
		assertEquals(1.0, BarrowmanDragCalculator.calculateViswanathBoattailFactor(lastTube(rocket), 2.0), 0.0);
	}

	@Test
	public void d3ZeroBoattailAngleHasNoEffect() {
		// eta -> 1 as the boattail angle -> 0 (previously 0.25 + 0.05*theta -> 0.25).
		double prevReduction = Double.MAX_VALUE;
		for (double deg : new double[] { 2.0, 0.5, 0.1, 0.02 }) {
			double eta = BarrowmanDragCalculator.calculateViswanathBoattailFactor(
					lastTube(reducerRocket(deg, 0.02)), 0.5);
			assertTrue(1.0 - eta < prevReduction, "reduction must shrink with the angle");
			prevReduction = 1.0 - eta;
		}
		assertTrue(prevReduction < 0.005, "near-zero boattail angle must leave base drag unchanged");
	}

	@Test
	public void d3ContinuousInBoattailAngle() {
		double prev = Double.NaN;
		for (double deg = 1.0; deg <= 30.0; deg += 0.01) {
			double eta = BarrowmanDragCalculator.calculateViswanathBoattailFactor(lastTube(reducerRocket(deg, 0.02)), 2.0);
			if (!Double.isNaN(prev)) {
				assertTrue(Math.abs(eta - prev) < 2e-3, "Viswanath factor step at " + deg + " deg");
			}
			prev = eta;
		}
	}

	// ---------------------------------------------------------------- D4

	@Test
	public void d4RoundedFinBaseAugmentationHasNoStepAtMach13() {
		Rocket rocket = finnedRocket(FinSet.CrossSection.ROUNDED, 4);
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BodyTube body = find(rocket, BodyTube.class);
		ArrayList<InstanceContext> ctx = config.getActiveInstances().get(body);
		assertNotNull(ctx);
		double prev = BarrowmanDragCalculator.calculateFinnedBaseAugmentation(body, ctx, config.getActiveInstances(), 1.1);
		for (int i = 1; i <= 4000; i++) {
			double m = 1.1 + i * 1e-4;
			double aug = BarrowmanDragCalculator.calculateFinnedBaseAugmentation(body, ctx, config.getActiveInstances(), m);
			assertTrue(Math.abs(aug - prev) < 1e-3, "finned base augmentation step at M" + m);
			prev = aug;
		}
	}

	// ---------------------------------------------------------------- D5

	@Test
	public void d5CrossflowSumsEveryFin() {
		int finCount = 4;
		Rocket rocket = finnedRocket(FinSet.CrossSection.SQUARE, finCount);
		FlightConfiguration config = rocket.getSelectedConfiguration();
		FinSet fins = find(rocket, FinSet.class);
		double alphaDeg = 85.0;
		double mach = 0.3;
		FlightConditions cond = conditions(config, mach, alphaDeg);
		double sin = Math.sin(Math.toRadians(alphaDeg));
		double bodyCd = SymmetricComponentCalc.getCrossflowDragCoefficient(mach * sin);
		double bodyArea = 0;
		for (RocketComponent c : rocket) {
			if (c instanceof info.openrocket.core.rocketcomponent.SymmetricComponent) {
				bodyArea += ((info.openrocket.core.rocketcomponent.SymmetricComponent) c).getComponentPlanformArea();
			}
		}
		// BasicTumbleStepper table: efficiency 1.81 for four fins, applied to the whole fin set.
		double expected = (1.42 * fins.getPlanformArea() * 1.81 + bodyCd * bodyArea) / cond.getRefArea() * sin * sin;
		AerodynamicForces f = new BarrowmanCalculator().getAerodynamicForces(config, cond, new WarningSet());
		assertEquals(expected, Math.abs(f.getCN()), expected * 1e-6);
	}

	@Test
	public void d5CrossflowMomentContinuousInCN() {
		// The Cm rescale must be 1 where crossflow first takes over (new CN = old CN) and
		// continuous in |CN| (previously it jumped from the scaled value to 0 at |CN| = 0.5).
		for (double cn : new double[] { 0.05, 0.3, 0.5, 0.7, 2.0 }) {
			assertEquals(1.0, BarrowmanDragCalculator.crossflowCmFactor(cn, cn), 1e-12);
		}
		double prev = BarrowmanDragCalculator.crossflowCmFactor(0.01, 3.0);
		for (int i = 1; i <= 2000; i++) {
			double cn = 0.01 + i * 0.0005;
			double factor = BarrowmanDragCalculator.crossflowCmFactor(cn, 3.0);
			assertTrue(Math.abs(factor - prev) < 0.05, "Cm factor step at |CN| = " + cn);
			prev = factor;
		}
	}

	// ---------------------------------------------------------------- D6

	@Test
	public void d6PowerOnReducesOnlyThePlumeBaseAfterLaminarBlend() {
		Rocket rocket = finnedRocket(FinSet.CrossSection.SQUARE, 3);
		rocket.setPerfectFinish(true);
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();

		FlightConditions off = conditions(config, 2.0, 0.0);
		Map<RocketComponent, AerodynamicForces> mapOff = calc.getForceAnalysis(config, off, new WarningSet());
		FlightConditions on = conditions(config, 2.0, 0.0);
		on.setThrustLevel(1.0);
		on.setNozzleAreaRatio(Double.NaN);
		Map<RocketComponent, AerodynamicForces> mapOn = calc.getForceAnalysis(config, on, new WarningSet());

		BodyTube body = find(rocket, BodyTube.class);
		FinSet fins = find(rocket, FinSet.class);
		assertEquals(0.4, BarrowmanDragCalculator.DEFAULT_POWER_ON_FACTOR, 1e-12,
				"unknown nozzle: A_e/A_b = 0.3 -> retained fraction 0.4");
		assertTrue(mapOff.get(body).getBaseCD() > 0);
		assertEquals(BarrowmanDragCalculator.DEFAULT_POWER_ON_FACTOR,
				mapOn.get(body).getBaseCD() / mapOff.get(body).getBaseCD(), 1e-9,
				"plume base reduced by exactly k, including its laminar part");
		assertTrue(mapOff.get(fins).getBaseCD() > 0);
		assertEquals(mapOff.get(fins).getBaseCD(), mapOn.get(fins).getBaseCD(), 1e-15,
				"fin trailing-edge base drag is not plume-filled");

		on.setThrustLevel(0.5);
		on.setNozzleAreaRatio(0.6);
		Map<RocketComponent, AerodynamicForces> mapHalf = calc.getForceAnalysis(config, on, new WarningSet());
		double k = BarrowmanDragCalculator.powerOnBaseDragFactor(0.6);
		assertEquals(1.0 - 0.5 * (1.0 - k), mapHalf.get(body).getBaseCD() / mapOff.get(body).getBaseCD(), 1e-9);
	}

	// ---------------------------------------------------------------- D7

	@Test
	public void d7SlenderBodyGateUsesCoreStackOnly() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.15, 0.025));
		BodyTube core = new BodyTube(0.50, 0.025, 0.001);
		stage.addChild(core);
		PodSet pods = new PodSet();
		core.addChild(pods);
		pods.setInstanceCount(4);
		pods.setRadiusOffset(0.06);
		pods.setAxialMethod(AxialMethod.TOP);
		pods.setAxialOffset(0.05);
		pods.addChild(new BodyTube(0.30, 0.012, 0.001));
		ready(rocket);

		FlightConfiguration config = rocket.getSelectedConfiguration();
		FlightConditions cond = conditions(config, 2.0, 0.0);
		// Core body L/D = 0.5/0.05 = 10 < 15; the four pods must not open the gate.
		assertEquals(0.0, BarrowmanDragCalculator.calculateSlenderBodyPressureCD(config, cond), 0.0);
	}

	// ---------------------------------------------------------------- D8

	@Test
	public void d8BaseDragOverrideStaysContinuous() {
		double saved = AblationConfig.baseDragAOverride;
		double nominal = BarrowmanDragCalculator.calculateBaseCD(1.5 + 1e-9);
		try {
			AblationConfig.baseDragAOverride = 0.08;
			double below = BarrowmanDragCalculator.calculateBaseCD(1.5 - 1e-9);
			double above = BarrowmanDragCalculator.calculateBaseCD(1.5 + 1e-9);
			assertEquals(above, below, 1e-7);
			assertEquals(nominal + 0.08 - 0.064, above, 1e-7);
		} finally {
			AblationConfig.baseDragAOverride = saved;
		}
		assertEquals((1 - Math.exp(-0.4016 * (1.5 - 0.6498))) / (0.7 * 2.25), nominal, 1e-7);
	}

	// ---------------------------------------------------------------- D9

	@Test
	public void d9StepStagnationUsesPitotCpMax() {
		for (double m = 1.1; m <= 6.0; m += 0.1) {
			double pitot = NormalShockRelations.totalPressureRatio(m) * Math.pow(1 + 0.2 * m * m, 3.5);
			double cpMax = 2.0 / (1.4 * m * m) * (pitot - 1.0);
			assertEquals(cpMax, BarrowmanDragCalculator.calculateStagnationCD(m) / 0.85, 0.01 * cpMax,
					"stagnation Cp at M" + m);
		}
	}

	// ---------------------------------------------------------------- D11

	@Test
	public void d11ThickBoundaryLayerLowersBaseDrag() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.30, 0.02));
		BodyTube body = new BodyTube(1.50, 0.02, 0.001);
		stage.addChild(body);
		ready(rocket);
		FlightConfiguration config = rocket.getSelectedConfiguration();
		ArrayList<InstanceContext> ctx = config.getActiveInstances().get(body);

		double subsonic = BarrowmanDragCalculator.calculateThickBLBaseMultiplier(body, ctx, config,
				conditions(config, 0.8, 0.0));
		assertEquals(1.0, subsonic, 0.0, "subsonic base drag unchanged");
		double prev = 1.0;
		for (double m : new double[] { 1.0, 1.1, 1.5, 2.5, 4.0 }) {
			double f = BarrowmanDragCalculator.calculateThickBLBaseMultiplier(body, ctx, config,
					conditions(config, m, 0.0));
			assertTrue(f < 1.0 && f > 0.5, "thick BL must lower base drag at M" + m + ", got " + f);
			if (m <= 1.1) {
				assertTrue(f <= prev, "ramps in through the transonic window");
			}
			prev = f;
		}
	}

	// ---------------------------------------------------------------- D12

	@Test
	public void d12GeometryCacheFollowsRocketChanges() {
		Rocket rocket = finnedRocket(FinSet.CrossSection.SQUARE, 4);
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();
		double before = calc.getAerodynamicForces(config, conditions(config, 2.0, 4.0), new WarningSet()).getCD();

		BodyTube body = find(rocket, BodyTube.class);
		body.setOuterRadius(0.03);
		double cached = calc.getAerodynamicForces(config, conditions(config, 2.0, 4.0), new WarningSet()).getCD();
		double fresh = new BarrowmanCalculator().getAerodynamicForces(config, conditions(config, 2.0, 4.0),
				new WarningSet()).getCD();
		assertNotEquals(before, fresh);
		assertEquals(fresh, cached, 1e-12, "reused calculator must see the geometry change");
	}
}
