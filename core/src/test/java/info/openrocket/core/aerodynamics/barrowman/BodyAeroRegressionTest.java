package info.openrocket.core.aerodynamics.barrowman;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import info.openrocket.core.util.TestParallel;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.aerodynamics.shocks.ObliqueShockSolver;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.models.atmosphere.AtmosphericConditions;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.RailButton;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.SymmetricComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TubeFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.Transformation;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;

/**
 * Regression tests for the body aerodynamics fixes: body-tube crossflow lift,
 * per-term centres of pressure, subsonic nose and flare pressure drag, the
 * forward-step double count, nose wave drag continuity, Newtonian Cp_max,
 * tube fins, the Kantrowitz limit and rail buttons.
 */
public class BodyAeroRegressionTest {

	private static final double R = 0.025;

	@BeforeAll
	public static void setup() {
		Application.setInjector(Guice.createInjector(new ServicesForTesting(), new PluginModule()));
	}

	// ---------------------------------------------------------------- helpers

	/** Ogive nose 0.15 m + body tube 0.35 m, both radius 25 mm: body L/D = 10. */
	private static Rocket makeOgiveRocket() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		rocket.enableEvents();
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 0.15, R);
		nose.setShapeParameter(1.0);
		stage.addChild(nose);
		stage.addChild(new BodyTube(0.35, R));
		return rocket;
	}

	private static Rocket makeNoseRocket(Transition.Shape shape, double param, double fineness) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		rocket.enableEvents();
		NoseCone nose = new NoseCone(shape, 2 * fineness * R, R);
		nose.setShapeParameter(param);
		stage.addChild(nose);
		stage.addChild(new BodyTube(0.5, R));
		return rocket;
	}

	private static SymmetricComponent child(Rocket rocket, int index) {
		return (SymmetricComponent) rocket.getChild(0).getChild(index);
	}

	private static FlightConditions conditions(Rocket rocket, double mach, double aoa) {
		FlightConditions c = new FlightConditions(rocket.getSelectedConfiguration());
		c.setMach(mach);
		c.setAOA(aoa);
		return c;
	}

	private static double pressureCD(RocketComponentCalc calc, FlightConditions c) {
		double mach = c.getMach();
		return calc.calculatePressureCD(c, BarrowmanCalculator.calculateStagnationCD(mach),
				BarrowmanCalculator.calculateBaseCD(mach), new WarningSet());
	}

	/** Nose pressure drag coefficient referenced to the nose base area. */
	private static double noseCd(Rocket rocket, double mach) {
		FlightConditions c = conditions(rocket, mach, 0);
		SymmetricComponent nose = child(rocket, 0);
		double frontal = Math.PI * nose.getAftRadius() * nose.getAftRadius();
		return pressureCD(new SymmetricComponentCalc(nose), c) * c.getRefArea() / frontal;
	}

	private static AerodynamicForces nonaxial(SymmetricComponent component, FlightConditions c) {
		AerodynamicForces forces = new AerodynamicForces();
		new SymmetricComponentCalc(component).calculateNonaxialForces(c, Transformation.IDENTITY, forces,
				new WarningSet());
		return forces;
	}

	private static double sin2(double a) {
		return Math.sin(a) * Math.sin(a);
	}

	// ---------------------------------------------------------------- B1 / B8

	@Test
	public void bodyTubeHasGalejsCrossflowLiftSubsonic() {
		Rocket rocket = makeOgiveRocket();
		SymmetricComponent tube = child(rocket, 1);
		double aoa = Math.toRadians(5);
		FlightConditions c = conditions(rocket, 0.5, aoa);
		AerodynamicForces f = nonaxial(tube, c);

		// Upstream / Galejs: CN = K (A_plan / A_ref) sin^2(alpha), K = 1.1, at the planform centroid
		double expected = 1.1 * tube.getComponentPlanformArea() / c.getRefArea() * sin2(aoa);
		assertEquals(expected, f.getCN(), 1e-12);
		assertEquals(tube.getComponentPlanformCenter(), f.getCP().getX(), 1e-12);
	}

	@Test
	public void bodyTubeHasJorgensenCrossflowLiftSupersonic() {
		Rocket rocket = makeOgiveRocket();
		SymmetricComponent tube = child(rocket, 1);
		double aoa = Math.toRadians(10);
		FlightConditions c = conditions(rocket, 2.0, aoa);
		AerodynamicForces f = nonaxial(tube, c);

		// Jorgensen: eta(L/D = 10) = 0.68, Cd_c(M sin alpha = 0.35) = 1.2
		double expected = 0.68 * 1.2 * tube.getComponentPlanformArea() / c.getRefArea() * sin2(aoa);
		assertEquals(expected, f.getCN(), 1e-9);
	}

	@Test
	public void bodyTubeCrossflowLiftContinuousThroughTransonic() {
		Rocket rocket = makeOgiveRocket();
		SymmetricComponent tube = child(rocket, 1);
		double aoa = Math.toRadians(6);
		double prev = nonaxial(tube, conditions(rocket, 0.6, aoa)).getCN();
		for (double m = 0.61; m <= 1.6; m += 0.01) {
			double cn = nonaxial(tube, conditions(rocket, m, aoa)).getCN();
			assertTrue(cn > 0, "tube crossflow CN must stay positive at M " + m);
			assertTrue(Math.abs(cn - prev) <= 0.02 * Math.max(cn, prev), "CN jump at M " + m + ": " + prev + " -> " + cn);
			prev = cn;
		}
	}

	@Test
	public void noseCpIsNormalForceWeightedMeanOfPotentialAndCrossflowTerms() {
		Rocket rocket = makeOgiveRocket();
		SymmetricComponent nose = child(rocket, 0);
		double aoa = Math.toRadians(5);
		FlightConditions c = conditions(rocket, 2.0, aoa);
		AerodynamicForces f = nonaxial(nose, c);

		// Supersonic potential term: DATCOM ogive-cylinder chart, f_N = 3, f_A / f_N = 2.33
		// (charted up to 2), CP as a fraction of l_N + l_A = 3 l_N
		double a1 = Math.PI * R * R;
		double cpBarrowman = (nose.getLength() * a1 - nose.getFullVolume()) / a1;
		double chartLength = 3 * nose.getLength();
		double[] chart = NoseCylinderSupersonicLift.evaluate(Math.sqrt(3), 3.0, 0.35 / 0.15, false,
				cpBarrowman / chartLength);
		double wPotential = chart[0] * a1 * c.getSincAOA() / c.getRefArea();
		double wCrossflow = 0.68 * 1.2 * nose.getComponentPlanformArea() / c.getRefArea()
				* c.getSinAOA() * c.getSincAOA();
		double expected = (wPotential * chart[1] * chartLength
				+ wCrossflow * nose.getComponentPlanformCenter()) / (wPotential + wCrossflow);
		assertEquals(expected, f.getCP().getX(), 1e-9);
	}

	// ---------------------------------------------------------------- B2

	@Test
	public void bluntConeHasUpstreamSubsonicPressureDrag() {
		// Fineness-1 cone: sin(phi) = 1/sqrt(5). Upstream: Cd(M->0) = 0.8 sin^2(phi) = 0.16,
		// a*M^b with b = 4.5 adds < 1e-5 at M 0.05.
		Rocket rocket = makeNoseRocket(Transition.Shape.CONICAL, 0, 1.0);
		assertEquals(0.16, noseCd(rocket, 0.05), 1e-4);
		assertTrue(noseCd(rocket, 0.8) > 0.2, "conical nose subsonic pressure drag must not be zeroed");
	}

	@Test
	public void nosePressureDragContinuousInMach() throws Exception {
		Object[][] shapes = {
				{ Transition.Shape.CONICAL, 0.0, 3.0 }, { Transition.Shape.CONICAL, 0.0, 1.0 },
				{ Transition.Shape.OGIVE, 1.0, 3.0 }, { Transition.Shape.OGIVE, 0.5, 4.0 },
				{ Transition.Shape.HAACK, 0.0, 3.0 }, { Transition.Shape.HAACK, 1.0 / 3, 5.0 },
				{ Transition.Shape.POWER, 0.3, 3.0 }, { Transition.Shape.POWER, 0.5, 3.0 },
				{ Transition.Shape.POWER, 0.75, 4.0 }, { Transition.Shape.PARABOLIC, 0.5, 3.0 },
				{ Transition.Shape.PARABOLIC, 1.0, 3.0 }, { Transition.Shape.ELLIPSOID, 0.0, 2.0 } };
		// The shapes are independent sweeps: run them on all cores (TestParallel reports the
		// first failing shape in this order, as the sequential loop did).
		TestParallel.map(Arrays.asList(shapes), s -> {
			Rocket rocket = makeNoseRocket((Transition.Shape) s[0], (Double) s[1], (Double) s[2]);
			double prev = noseCd(rocket, 0.1);
			for (int i = 1; i <= 1580; i++) {
				double m = 0.1 + 0.005 * i;
				double cd = noseCd(rocket, m);
				assertTrue(Double.isFinite(cd) && cd >= 0, s[0] + " " + s[1] + " invalid Cd at M " + m);
				double jump = Math.abs(cd - prev);
				assertTrue(jump <= Math.max(0.01, 0.1 * Math.max(cd, prev)),
						String.format("%s %.2f f=%.1f: Cd jumps %.4f -> %.4f at M %.3f", s[0], s[1], s[2], prev, cd, m));
				prev = cd;
			}
			return null;
		});
	}

	// ---------------------------------------------------------------- B5

	@Test
	public void powerNoseWaveDragContinuousInShapeParameter() throws Exception {
		double[] machs = { 1.2, 1.4, 1.6, 2.0, 3.0, 4.5, 6.0, 8.0 };
		List<Integer> shapeSteps = new ArrayList<>();
		for (int k = 0; k <= 80; k++) {
			shapeSteps.add(k);
		}
		for (double fineness : new double[] { 3.0, 5.0 }) {
			double[][] cd = new double[machs.length][81];
			// Each shape parameter is an independent nose: evaluate them on all cores.
			List<double[]> columns = TestParallel.map(shapeSteps, k -> {
				Rocket rocket = makeNoseRocket(Transition.Shape.POWER, 0.2 + k / 100.0, fineness);
				double[] column = new double[machs.length];
				for (int j = 0; j < machs.length; j++) {
					column[j] = noseCd(rocket, machs[j]);
				}
				return column;
			});
			for (int k = 0; k <= 80; k++) {
				for (int j = 0; j < machs.length; j++) {
					cd[j][k] = columns.get(k)[j];
				}
			}
			for (int j = 0; j < machs.length; j++) {
				for (int k = 1; k <= 80; k++) {
					double jump = Math.abs(cd[j][k] - cd[j][k - 1]);
					// Up to M 1.5 the TR-R-100 tables (interpolated linearly in n) contribute, and they
					// are steep (but smooth) towards the flat face at n = 0: a step is only a
					// discontinuity if it also stands out from its neighbouring steps.
					double neighbours = Math.max(k > 1 ? Math.abs(cd[j][k - 1] - cd[j][k - 2]) : 0,
							k < 80 ? Math.abs(cd[j][k + 1] - cd[j][k]) : 0);
					boolean smallStep = jump <= 0.1 * Math.max(cd[j][k], cd[j][k - 1]) + 1e-3;
					boolean smoothStep = machs[j] < 1.5 && jump <= 1.5 * neighbours;
					assertTrue(smallStep || smoothStep, String.format("f=%.0f M %.1f: Cd jumps %.4f -> %.4f at n = %.2f",
							fineness, machs[j], cd[j][k - 1], cd[j][k], 0.2 + k / 100.0));
				}
			}
		}
	}

	@Test
	public void bluntPowerNoseHasMoreWaveDragThanSharpOne() {
		// The former Dahlem-Buck factor 0.6 + 0.4 n gave blunter power noses less drag
		for (double m : new double[] { 2.0, 3.0, 4.0 }) {
			double blunt = noseCd(makeNoseRocket(Transition.Shape.POWER, 0.3, 3), m);
			double sharp = noseCd(makeNoseRocket(Transition.Shape.POWER, 0.7, 3), m);
			assertTrue(blunt > sharp, "M " + m + ": n=0.3 " + blunt + " vs n=0.7 " + sharp);
		}
	}

	@Test
	public void nosePressureDragIndependentOfScale() {
		Rocket small = makeNoseRocket(Transition.Shape.HAACK, 0.0, 4.0);
		Rocket large = new Rocket();
		AxialStage stage = new AxialStage();
		large.addChild(stage);
		large.enableEvents();
		NoseCone nose = new NoseCone(Transition.Shape.HAACK, 2 * 4.0 * 0.1, 0.1);
		stage.addChild(nose);
		stage.addChild(new BodyTube(1.0, 0.1));
		for (double m : new double[] { 0.5, 1.1, 2.0, 5.0 }) {
			assertEquals(noseCd(small, m), noseCd(large, m), 1e-9);
		}
	}

	// ---------------------------------------------------------------- B3

	private static Rocket makeFlareRocket() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		rocket.enableEvents();
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.15, R));
		stage.addChild(new BodyTube(0.3, R));
		Transition flare = new Transition();
		flare.setShapeType(Transition.Shape.CONICAL);
		flare.setForeRadiusAutomatic(false);
		flare.setAftRadiusAutomatic(false);
		flare.setForeRadius(R);
		flare.setAftRadius(0.035);
		flare.setLength(0.05);
		stage.addChild(flare);
		stage.addChild(new BodyTube(0.3, 0.035));
		return rocket;
	}

	@Test
	public void flareHasTaylorMaccollPressureDragSupersonic() {
		Rocket rocket = makeFlareRocket();
		SymmetricComponent flare = child(rocket, 2);
		FlightConditions c = conditions(rocket, 2.5, 0);
		double annulus = Math.PI * (0.035 * 0.035 - R * R);
		double cone = ObliqueShockSolver.conePressureCoefficient(2.5, Math.atan(0.010 / 0.05), 1.4);
		assertEquals(cone * annulus / c.getRefArea(), pressureCD(new SymmetricComponentCalc(flare), c),
				0.01 * cone * annulus / c.getRefArea());
	}

	@Test
	public void flareHasSubsonicPressureDrag() {
		Rocket rocket = makeFlareRocket();
		SymmetricComponent flare = child(rocket, 2);
		assertTrue(pressureCD(new SymmetricComponentCalc(flare), conditions(rocket, 0.5, 0)) > 0);
	}

	// ---------------------------------------------------------------- B4

	@Test
	public void forwardStepIsNotChargedOnTheSteppedComponent() {
		Rocket rocket = makeFlareRocket();
		stepRocket(rocket);
		SymmetricComponent bigTube = child(rocket, 2);
		for (double m : new double[] { 0.5, 1.2, 2.0, 3.0 }) {
			assertEquals(0.0, pressureCD(new SymmetricComponentCalc(bigTube), conditions(rocket, m, 0)), 0.0,
					"step annulus drag belongs to BarrowmanDragCalculator only (M " + m + ")");
		}
	}

	private static void stepRocket(Rocket rocket) {
		AxialStage stage = (AxialStage) rocket.getChild(0);
		while (stage.getChildCount() > 2) {
			stage.removeChild(2);
		}
		stage.addChild(new BodyTube(0.3, 0.035));
	}

	// ---------------------------------------------------------------- B9

	@Test
	public void newtonianCpMaxUsesFreeStreamDynamicPressure() {
		// Cold: post-shock temperature (about 268 K) below 300 K, where the effective gamma is
		// exactly 1.4 (S7), so the result is the Rayleigh pitot Cp
		assertEquals(SymmetricComponentCalc.calculateCpMax(3.0, 1.4),
				SymmetricComponentCalc.calculateNewtonianCpMax(3.0, 100.0), 1e-12);

		// Hot: frozen 1.4 normal shock, effective gamma at the post-shock static temperature
		// for the isentropic compression to stagnation, free-stream q with gamma 1.4
		double mach = 8.0;
		double t = 220.0;
		double p2 = 1 + 2 * 1.4 / 2.4 * (mach * mach - 1);
		double m2sq = (mach * mach + 2 / 0.4) / (2 * 1.4 / 0.4 * mach * mach - 1);
		double t2 = t * p2 * (2 + 0.4 * mach * mach) / (2.4 * mach * mach);
		double g = AtmosphericConditions.effectiveGamma(t2);
		double p02 = p2 * Math.pow(1 + (g - 1) / 2 * m2sq, g / (g - 1));
		double expected = (p02 - 1) / (0.7 * mach * mach);
		assertEquals(expected, SymmetricComponentCalc.calculateNewtonianCpMax(mach, t), 1e-9);
	}

	// ---------------------------------------------------------------- B6

	@Test
	public void kantrowitzLimitDividesByTotalPressureRatio() {
		// (A*/A)(2) = 0.592593, (p02/p01)(2) = 0.720874 -> 0.822048
		assertEquals(0.592593 / 0.720874, KantrowitzLimit.kantrowitzFunction(2.0, 1.4), 1e-5);
		// The hypersonic limit for gamma = 1.4 is 0.6
		assertEquals(0.6, KantrowitzLimit.kantrowitzFunction(50.0, 1.4), 0.01);
		// A straight bore (no contraction) starts as soon as the flow is supersonic
		assertTrue(KantrowitzLimit.computeStartMachForAreaRatio(1.0, 1.4) < 1.01);
	}

	@Test
	public void tubeFinPressureDragContinuousThroughMachOne() {
		Rocket rocket = makeOgiveRocket();
		TubeFinSet tubes = new TubeFinSet();
		tubes.setFinCount(6);
		tubes.setOuterRadius(0.01);
		tubes.setLength(0.06);
		tubes.setThickness(0.001);
		tubes.setAxialMethod(AxialMethod.BOTTOM);
		rocket.getChild(0).getChild(1).addChild(tubes);
		TubeFinSetCalc calc = new TubeFinSetCalc(tubes);

		double prev = pressureCD(calc, conditions(rocket, 0.9, 0));
		for (double m = 0.901; m <= 1.6; m += 0.001) {
			double cd = pressureCD(calc, conditions(rocket, m, 0));
			assertTrue(Math.abs(cd - prev) <= 0.03 * Math.max(cd, prev), "tube fin Cd jump at M " + m + ": " + prev + " -> " + cd);
			prev = cd;
		}
	}

	// ---------------------------------------------------------------- B7

	private static RailButton addButton(Rocket rocket, double od, double height) {
		RailButton button = new RailButton(od, height);
		button.setInstanceCount(2);
		rocket.getChild(0).getChild(1).addChild(button);
		return button;
	}

	@Test
	public void railButtonSubsonicDragScalesWithStagnationCoefficient() {
		Rocket rocket = makeOgiveRocket();
		RailButtonCalc calc = new RailButtonCalc(addButton(rocket, 0.01, 0.008));
		FlightConditions c = conditions(rocket, 0.3, 0);
		// Upstream's linear-profile model scales with the stagnation coefficient passed in; the default
		// boundary-layer-immersed model evaluates it at the local Mach number of each strip instead.
		info.openrocket.core.aerodynamics.AblationConfig.railButtonBoundaryLayerImmersion = false;
		double a, b;
		try {
			a = calc.calculatePressureCD(c, 0.9, 0.12, new WarningSet());
			b = calc.calculatePressureCD(c, 1.8, 0.12, new WarningSet());
		} finally {
			info.openrocket.core.aerodynamics.AblationConfig.reset();
		}
		assertTrue(a > 0);
		assertEquals(2 * a, b, 1e-15);
	}

	@Test
	public void lowProfileRailButtonStillHasDrag() {
		Rocket rocket = makeOgiveRocket();
		RailButtonCalc calc = new RailButtonCalc(addButton(rocket, 0.012, 0.005));
		assertTrue(pressureCD(calc, conditions(rocket, 0.5, 0)) > 0);
		assertTrue(pressureCD(calc, conditions(rocket, 2.0, 0)) > 0);
	}

	@Test
	public void railButtonDragContinuousAcrossBlend() {
		Rocket rocket = makeOgiveRocket();
		RailButtonCalc calc = new RailButtonCalc(addButton(rocket, 0.01, 0.008));
		double prev = pressureCD(calc, conditions(rocket, 0.7, 0));
		for (double m = 0.701; m <= 1.3; m += 0.001) {
			double cd = pressureCD(calc, conditions(rocket, m, 0));
			assertTrue(Math.abs(cd - prev) <= 0.03 * Math.max(cd, prev), "rail button Cd jump at M " + m + ": " + prev + " -> " + cd);
			prev = cd;
		}
	}
}
