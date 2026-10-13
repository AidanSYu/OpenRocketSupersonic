package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.TestRockets;

/**
 * Total drag coefficient must be continuous in Mach from M 0.1 to M 6.
 * <p>
 * CD(M) is sampled every 0.01 Mach at zero angle of attack. Two checks:
 * <ul>
 *   <li>no step between neighbouring samples exceeds a few percent of CD
 *       (the steep but smooth transonic drag rise stays below this);</li>
 *   <li>no isolated jump: each step differs from the mean of its two
 *       neighbouring steps by less than 2% of CD. A discontinuity shows up as
 *       one step far from its neighbours; a steep smooth rise does not.</li>
 * </ul>
 */
public class DragMachContinuityTest {

	private static final double MACH_START = 0.1;
	private static final double MACH_END = 6.0;
	private static final double MACH_STEP = 0.01;

	/** Largest allowed |CD(M+dM) - CD(M)| relative to CD. */
	private static final double MAX_RELATIVE_STEP = 0.03;
	/**
	 * Largest allowed deviation of one step from the mean of its neighbours,
	 * relative to CD. Slope kinks (C0 joins) give about half the slope change and
	 * stay near 1%; a genuine step of more than 2% of CD trips it.
	 */
	private static final double MAX_STEP_IRREGULARITY = 0.02;

	@BeforeAll
	static void setup() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		Injector injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	private static Rocket rocket(String name) {
		switch (name) {
			case "alpha3":
				return TestRockets.makeEstesAlphaIII();
			case "roundedFins":
				return finned(FinSet.CrossSection.ROUNDED, false);
			case "boattailHpr":
				return finned(FinSet.CrossSection.SQUARE, true);
			default:
				throw new IllegalArgumentException(name);
		}
	}

	/** 54 mm HPR-like airframe with four fins, optionally ending in a boattail. */
	private static Rocket finned(FinSet.CrossSection crossSection, boolean boattail) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.25, 0.027));
		BodyTube body = new BodyTube(0.90, 0.027, 0.001);
		stage.addChild(body);
		TrapezoidFinSet fins = new TrapezoidFinSet(4, 0.10, 0.05, 0.04, 0.06);
		fins.setThickness(0.003);
		fins.setCrossSection(crossSection);
		body.addChild(fins);
		fins.setAxialMethod(AxialMethod.BOTTOM);
		fins.setAxialOffset(0.0);
		if (boattail) {
			Transition tail = new Transition();
			tail.setShapeType(Transition.Shape.CONICAL);
			tail.setForeRadius(0.027);
			tail.setAftRadius(0.020);
			tail.setLength(0.05);
			stage.addChild(tail);
		}
		rocket.enableEvents();
		rocket.getSelectedConfiguration().setAllStages();
		return rocket;
	}

	@ParameterizedTest
	@ValueSource(strings = { "alpha3", "roundedFins", "boattailHpr" })
	public void totalDragIsContinuousInMach(String name) {
		Rocket rocket = rocket(name);
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();

		int n = (int) Math.round((MACH_END - MACH_START) / MACH_STEP) + 1;
		double[] mach = new double[n];
		double[] cd = new double[n];
		for (int i = 0; i < n; i++) {
			mach[i] = MACH_START + i * MACH_STEP;
			FlightConditions conditions = new FlightConditions(config);
			conditions.setMach(mach[i]);
			conditions.setAOA(0.0);
			cd[i] = calc.getAerodynamicForces(config, conditions, new WarningSet()).getCD();
			assertTrue(Double.isFinite(cd[i]) && cd[i] > 0, name + ": CD at M" + mach[i] + " = " + cd[i]);
		}

		double worstRelStep = 0;
		double worstRelStepMach = 0;
		for (int i = 1; i < n; i++) {
			double rel = Math.abs(cd[i] - cd[i - 1]) / cd[i - 1];
			if (rel > worstRelStep) {
				worstRelStep = rel;
				worstRelStepMach = mach[i];
			}
		}
		double worstIrregularity = 0;
		double worstIrregularityMach = 0;
		for (int i = 2; i < n - 1; i++) {
			double step = cd[i] - cd[i - 1];
			double neighbours = 0.5 * ((cd[i - 1] - cd[i - 2]) + (cd[i + 1] - cd[i]));
			double irregularity = Math.abs(step - neighbours) / cd[i - 1];
			if (irregularity > worstIrregularity) {
				worstIrregularity = irregularity;
				worstIrregularityMach = mach[i];
			}
		}

		assertTrue(worstRelStep < MAX_RELATIVE_STEP, String.format(
				"%s: CD step of %.2f%% between M%.2f and M%.2f", name, 100 * worstRelStep,
				worstRelStepMach - MACH_STEP, worstRelStepMach));
		assertTrue(worstIrregularity < MAX_STEP_IRREGULARITY, String.format(
				"%s: CD jump of %.2f%% at M%.2f (step deviates from its neighbours)", name,
				100 * worstIrregularity, worstIrregularityMach));
	}
}
