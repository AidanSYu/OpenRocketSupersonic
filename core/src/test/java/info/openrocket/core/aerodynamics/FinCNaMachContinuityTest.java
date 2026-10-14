package info.openrocket.core.aerodynamics;

import java.util.Arrays;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.Future;
import java.util.stream.Stream;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;

import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.TestParallel;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;

import info.openrocket.core.aerodynamics.barrowman.FinSetCalc;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.Transformation;

/**
 * Fin-set CNa must vary continuously with Mach number from M 0.1 to M 8.
 * <p>
 * Several regime switches in {@link FinSetCalc} used to be hard steps: the transonic
 * similarity override stopped at a freestream gate of M 2.0 (a ~50% CNa step for 54-65 deg
 * swept fins), the Pitts-Nielsen-Kaattari factor was cut off at M 1.3, and the K1 tables
 * ended at M 4.9. A trajectory stepper sees any such step as a kick in the restoring moment.
 * This sweeps swept fins of several thicknesses in steps of 0.005 and bounds the relative
 * change between neighbouring samples.
 */
public class FinCNaMachContinuityTest extends BaseTestCase {

	private static final double ROOT_CHORD = 0.15;
	private static final double TIP_CHORD = 0.06;
	private static final double SPAN = 0.10;
	private static final double BODY_RADIUS = 0.05;

	private static final double MACH_MIN = 0.1;
	private static final double MACH_MAX = 8.0;
	private static final double MACH_STEP = 0.005;
	private static final double MAX_RELATIVE_STEP = 0.02;

	private static TrapezoidFinSet makeFins(double sweepDeg, double thicknessRatio) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);

		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 0.4, BODY_RADIUS);
		stage.addChild(nose);
		BodyTube body = new BodyTube(1.0, BODY_RADIUS, 0.002);
		stage.addChild(body);

		double sweepLength = SPAN * Math.tan(Math.toRadians(sweepDeg));
		TrapezoidFinSet fins = new TrapezoidFinSet(4, ROOT_CHORD, TIP_CHORD, sweepLength, SPAN);
		fins.setCrossSection(FinSet.CrossSection.HEXAGONAL);
		double mac = 2.0 / 3.0 * (ROOT_CHORD + TIP_CHORD - ROOT_CHORD * TIP_CHORD / (ROOT_CHORD + TIP_CHORD));
		fins.setThickness(thicknessRatio * mac);
		fins.setAxialMethod(AxialMethod.BOTTOM);
		fins.setAxialOffset(0.0);
		body.addChild(fins);
		rocket.enableEvents();
		return fins;
	}

	private static double finSetCNa(FinSetCalc calc, FinSet fins, FlightConditions conditions) {
		AerodynamicForces sum = new AerodynamicForces().zero();
		AerodynamicForces f = new AerodynamicForces();
		WarningSet warnings = new WarningSet();
		int n = fins.getFinCount();
		for (int i = 0; i < n; i++) {
			calc.calculateNonaxialForces(conditions, Transformation.rotate_x(2 * Math.PI * i / n), f, warnings);
			sum.merge(f);
		}
		return sum.getCP().getWeight();
	}

	/** The fin sets swept: leading-edge sweep (deg) and thickness ratio. */
	private static final double[][] FINS = {
			{ 30, 0.03 }, { 30, 0.06 }, { 30, 0.09 }, { 30, 0.12 },
			{ 45, 0.03 }, { 45, 0.06 }, { 45, 0.09 }, { 45, 0.12 },
			{ 60, 0.03 }, { 60, 0.06 }, { 60, 0.09 }, { 60, 0.12 },
			{ 70, 0.03 }, { 70, 0.06 }, { 70, 0.09 }, { 70, 0.12 },
	};

	/** Outcome of one Mach sweep. */
	private static final class Sweep {
		/** Message of the first non-positive or non-finite CNa, or null. */
		String invalid;
		double worst;
		double worstMach = MACH_MIN;
	}

	/**
	 * The sixteen sweeps are independent: all of them start on the TestParallel pool before
	 * the first test, and each parameterized invocation checks its own (identical) result.
	 */
	private static final Map<String, Future<TestLog.Captured<Sweep>>> SWEEPS = new ConcurrentHashMap<>();

	private static String key(double sweepDeg, double thicknessRatio) {
		return sweepDeg + "/" + thicknessRatio;
	}

	@BeforeAll
	static void startSweeps() {
		for (double[] f : FINS) {
			SWEEPS.put(key(f[0], f[1]), TestParallel.submit(() -> sweep(f[0], f[1])));
		}
	}

	@AfterAll
	static void awaitSweeps() {
		TestParallel.awaitQuietly(SWEEPS.values());
		SWEEPS.clear();
	}

	static Stream<Arguments> fins() {
		return Arrays.stream(FINS).map(f -> Arguments.of(f[0], f[1]));
	}

	private static Sweep sweep(double sweepDeg, double thicknessRatio) {
		TrapezoidFinSet fins = makeFins(sweepDeg, thicknessRatio);
		FinSetCalc calc = new FinSetCalc(fins);
		FlightConditions conditions = new FlightConditions(
				((Rocket) fins.getRoot()).getSelectedConfiguration());
		conditions.setAOA(Math.toRadians(2.0));
		conditions.setTheta(0.0);

		Sweep result = new Sweep();
		int n = (int) Math.round((MACH_MAX - MACH_MIN) / MACH_STEP);
		conditions.setMach(MACH_MIN);
		double prev = finSetCNa(calc, fins, conditions);
		for (int i = 1; i <= n; i++) {
			double mach = MACH_MIN + i * MACH_STEP;
			conditions.setMach(mach);
			double cna = finSetCNa(calc, fins, conditions);
			if (!(cna > 0 && Double.isFinite(cna))) {
				result.invalid = "CNa must be positive and finite at M=" + mach;
				return result;
			}
			double step = Math.abs(cna - prev) / prev;
			if (step > result.worst) {
				result.worst = step;
				result.worstMach = mach;
			}
			prev = cna;
		}
		return result;
	}

	@ParameterizedTest(name = "LE sweep {0} deg, t/c {1}")
	@MethodSource("fins")
	void finCNaHasNoStepInMach(double sweepDeg, double thicknessRatio) throws Exception {
		Future<TestLog.Captured<Sweep>> prefetched = SWEEPS.get(key(sweepDeg, thicknessRatio));
		Sweep result = prefetched != null ? TestParallel.get(prefetched) : sweep(sweepDeg, thicknessRatio);
		assertTrue(result.invalid == null, result.invalid);
		assertTrue(result.worst <= MAX_RELATIVE_STEP,
				String.format("CNa changes by %.2f%% between M=%.3f and M=%.3f (limit %.0f%% per %.3f Mach)",
						100 * result.worst, result.worstMach - MACH_STEP, result.worstMach, 100 * MAX_RELATIVE_STEP, MACH_STEP));
	}
}
