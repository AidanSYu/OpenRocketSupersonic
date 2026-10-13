package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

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
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.TestRockets;

/**
 * D1: the normal force is already resolved into the wind axes by the simulation, so adding
 * CDi = CN * sin(alpha) to CD counted the lift-dependent drag twice. These tests used to require
 * that term; they now pin that CD is exactly friction + pressure + base + override at any angle
 * of attack, as upstream OpenRocket reports it.
 */
public class LiftInducedDragTest {

	@BeforeAll
	static void setup() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		Injector injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	/**
	 * Build a simple rocket: ogive nose + body tube (no fins).
	 */
	private Rocket makeFinlessRocket() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);

		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 0.10, 0.02);
		stage.addChild(nose);

		BodyTube body = new BodyTube(0.30, 0.02, 0.001);
		stage.addChild(body);

		return rocket;
	}

	/**
	 * Build a rocket with fins: ogive nose + body tube + trapezoidal fins.
	 */
	private Rocket makeRocketWithFins() {
		// Use Estes Alpha III which has fins and thus higher CNa
		return TestRockets.makeEstesAlphaIII();
	}

	private AerodynamicForces computeForces(Rocket rocket, double aoaRad) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(0.3);
		conditions.setAOA(aoaRad);
		WarningSet warnings = new WarningSet();
		return calc.getAerodynamicForces(config, conditions, warnings);
	}

	private static double componentSum(AerodynamicForces forces) {
		return forces.getFrictionCD() + forces.getPressureCD() + forces.getBaseCD() + forces.getOverrideCD();
	}

	@Test
	public void inducedDragZeroAtZeroAoA() {
		AerodynamicForces forces = computeForces(makeRocketWithFins(), 0.0);
		assertEquals(componentSum(forces), forces.getCD(), 1e-10,
				"At zero AoA, total CD should equal component sum with no induced drag");
	}

	/** D1: formerly required CDi > 0 at 5 deg; CD is now the component sum. */
	@Test
	public void inducedDragPositiveAtNonzeroAoA() {
		AerodynamicForces forces = computeForces(makeRocketWithFins(), Math.toRadians(5.0));
		assertEquals(componentSum(forces), forces.getCD(), 1e-10,
				"At 5 deg AoA, CD must not carry a CN sin(alpha) term");
	}

	/** D1: formerly required CDi(10 deg) > CDi(5 deg); both are now zero. */
	@Test
	public void inducedDragIncreasesWithAoA() {
		for (double deg : new double[] { 5.0, 10.0 }) {
			AerodynamicForces forces = computeForces(makeRocketWithFins(), Math.toRadians(deg));
			assertEquals(componentSum(forces), forces.getCD(), 1e-10, "no induced term at " + deg + " deg");
		}
	}

	/** D1: formerly required more CDi with fins than without; neither carries one now. */
	@Test
	public void inducedDragIncreasesWithCNa() {
		double alpha = Math.toRadians(5.0);
		AerodynamicForces finless = computeForces(makeFinlessRocket(), alpha);
		AerodynamicForces withFins = computeForces(makeRocketWithFins(), alpha);
		assertEquals(componentSum(finless), finless.getCD(), 1e-10, "finless");
		assertEquals(componentSum(withFins), withFins.getCD(), 1e-10, "with fins");
	}

	/**
	 * D1: formerly required 0.1 &lt; CDi &lt; 5 at 10 deg (about CN sin(alpha) = 0.78 for the
	 * Alpha III). The lift-dependent drag is now carried only by CN in the simulation.
	 */
	@Test
	public void inducedDragMagnitudeReasonable() {
		AerodynamicForces forces = computeForces(makeRocketWithFins(), Math.toRadians(10.0));
		assertEquals(componentSum(forces), forces.getCD(), 1e-10);
		assertTrue(forces.getCN() > 0.1, "the lift is still there, as normal force: CN=" + forces.getCN());
	}

	/**
	 * D1: formerly required CD(5 deg) &gt; CD(0 deg) from CDi. Without it the zero-lift drag
	 * terms at M 0.3 do not depend on alpha, so CD is unchanged (as upstream).
	 */
	@Test
	public void totalDragIncreasesWithAoA() {
		Rocket rocket = makeRocketWithFins();
		AerodynamicForces forces0 = computeForces(rocket, 0.0);
		AerodynamicForces forces5 = computeForces(rocket, Math.toRadians(5.0));
		assertEquals(forces0.getCD(), forces5.getCD(), 1e-10);
	}
}
