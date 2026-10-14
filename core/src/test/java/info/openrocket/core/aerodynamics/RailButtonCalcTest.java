package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import info.openrocket.core.logging.WarningSet;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.aerodynamics.barrowman.RailButtonCalc;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.RailButton;
import info.openrocket.core.rocketcomponent.LaunchLug;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.MathUtil;
import info.openrocket.core.util.TestRockets;

public class RailButtonCalcTest {
	protected final double EPSILON = 0.0001;

	private static Injector injector;

	@BeforeAll
	public static void setup() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();

		injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	@Test
	public void testRailButtons() {

		Rocket rocket = TestRockets.makeEstesAlphaIII();
		FlightConfiguration config = rocket.getSelectedConfiguration();

		// Get the body tube...
		BodyTube tube = (BodyTube) rocket.getChild(0).getChild(1);

		// Replace the launch lug with a (single) railbutton
		LaunchLug lug = (LaunchLug) tube.getChild(1);
		rocket.removeChild(lug);

		RailButton button = new RailButton();
		tube.addChild(button);

		// Button parameters from Binder Design standard 1010
		button.setOuterDiameter(0.011);
		button.setInnerDiameter(0.006);

		button.setBaseHeight(0.002);
		button.setFlangeHeight(0.002);
		button.setTotalHeight(0.008);

		button.setAxialMethod(AxialMethod.ABSOLUTE);
		button.setAxialOffset(1.0);

		// Set up flight conditions at subsonic speed (below Phase 7c wave drag blend)
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(0.8);

		BarrowmanCalculator barrowmanObj = new BarrowmanCalculator();
		RailButtonCalc calcObj = new RailButtonCalc(button);

		// Compute pressure CD from the rail button calculator
		WarningSet warnings = new WarningSet();
		double stagnation = BarrowmanDragCalculator.calculateStagnationCD(conditions.getMach());
		double testcd;
		double legacy;
		try {
			AblationConfig.railButtonBoundaryLayerImmersion = false;
			legacy = new RailButtonCalc(button).calculatePressureCD(conditions, stagnation, 0, warnings);
		} finally {
			AblationConfig.reset();
		}
		testcd = calcObj.calculatePressureCD(conditions, stagnation, 0, warnings);

		assertTrue(testcd > 0, "Rail button CD should be positive, got " + testcd);
		assertFalse(Double.isNaN(testcd), "Rail button CD should not be NaN");

		// Upstream's linear-profile model (knob off) keeps its regression value.
		assertEquals(0.01729, legacy, 0.001, "legacy rail button CD regression baseline");

		// Default model: the face sits in the 1/7-power boundary layer. Cross-check against
		// Hoerner (1965) p. 5-6 Eq. 9, q_eff/q = 0.75 (h/delta)^(1/3), with the face coefficient
		// taken between its value at the free-stream Mach number (upper bound: the local Mach in
		// the layer is lower) and at half of it.
		double x = button.toAbsolute(button.getInstanceOffsets()[0])[0].getX();
		double delta = BarrowmanDragCalculator.turbulentBoundaryLayerThickness(x, 0.8,
				conditions.getAtmosphericConditions().getTemperature(), conditions);
		double h = button.getTotalHeight();
		double qEff = 0.75 * Math.cbrt(Math.min(h / delta, 1.0));
		double area = (h * button.getOuterDiameter()
				- (button.getOuterDiameter() - button.getInnerDiameter()) * button.getInnerHeight())
				/ conditions.getRefArea();
		double upper = qEff * 1.767 * stagnation * area; // Gowen & Perkins Cd at M 0.8
		double lower = qEff * 1.3 * BarrowmanDragCalculator.calculateStagnationCD(0.4) * area;
		assertTrue(testcd < 1.1 * upper && testcd > 0.9 * lower,
				String.format("immersed CD %.4f outside Hoerner Eq. 9 bounds [%.4f, %.4f]", testcd, lower, upper));
	}
}
