package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.Map;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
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
 * A sharp cone with an attached shock keeps its exact (Taylor-Maccoll) surface pressure at
 * hypersonic Mach numbers. Modified Newtonian, which the shock-expansion shapes blend into
 * above M 4-6, is 15-35% low on sharp cones of 5-16 deg at M 6-9 (8 deg at M 9: 0.035 against 0.045).
 */
public class HypersonicConePressureTest {

	@BeforeAll
	public static void setup() {
		Application.setInjector(Guice.createInjector(new ServicesForTesting(), new PluginModule()));
	}

	@Test
	public void sharpConePressureDragIsTaylorMaccollAboveTheNewtonianBlend() {
		double radius = 0.05;
		for (double thetaDeg : new double[] { 5.56, 8, 12, 16 }) {
			double theta = Math.toRadians(thetaDeg);
			Rocket rocket = new Rocket();
			AxialStage stage = new AxialStage();
			rocket.addChild(stage);
			NoseCone nose = new NoseCone(Transition.Shape.CONICAL, radius / Math.tan(theta), radius);
			stage.addChild(nose);
			stage.addChild(new BodyTube(0.5, radius, 0.001));
			rocket.enableEvents();
			FlightConfiguration config = rocket.getSelectedConfiguration();
			for (double mach : new double[] { 6.5, 9.0 }) {
				FlightConditions c = new FlightConditions(config);
				c.setMach(mach);
				c.setAOA(0);
				Map<RocketComponent, AerodynamicForces> forces = new BarrowmanCalculator().getForceAnalysis(config,
						c, new WarningSet());
				double cdOnBase = forces.get(nose).getPressureCD() * c.getRefArea() / (Math.PI * radius * radius);
				double exact = SymmetricComponentCalc.calculateConeSurfaceCp(mach, theta);
				assertEquals(exact, cdOnBase, 0.02 * exact, thetaDeg + " deg cone at M " + mach);
			}
		}
	}
}
