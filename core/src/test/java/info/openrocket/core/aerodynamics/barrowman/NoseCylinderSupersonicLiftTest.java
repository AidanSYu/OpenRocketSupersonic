package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.Transformation;

/** DATCOM supersonic nose-cylinder lift (Section 4.2.1.1-21, 4.2.2.1-23). */
public class NoseCylinderSupersonicLiftTest {

	@BeforeAll
	public static void setup() {
		Application.setInjector(Guice.createInjector(new ServicesForTesting(), new PluginModule()));
	}

	@Test
	public void tendsToSlenderBodyAtSonicSpeed() {
		double[] r = NoseCylinderSupersonicLift.evaluate(0.0, 3.0, 2.0, false, 0.15);
		assertEquals(2.0, r[0], 1e-12);
		assertEquals(0.15, r[1], 1e-12);
	}

	@Test
	public void reproducesChartValues() {
		// Figure 4.2.1.1-21a at beta / f_N = 1.05, f_A / f_N = 2: 3.26; f_A / f_N = 0: 2.21
		assertEquals(3.26, NoseCylinderSupersonicLift.evaluate(1.05 * 3, 3.0, 2.0, false, 0.2)[0], 1e-9);
		assertEquals(2.21, NoseCylinderSupersonicLift.evaluate(1.05 * 3, 3.0, 0.0, false, 0.2)[0], 1e-9);
		// Figure 4.2.2.1-23b: a cone alone has its CP at two thirds of its length
		assertEquals(0.667, NoseCylinderSupersonicLift.evaluate(2.0, 3.0, 0.0, true, 0.6)[1], 1e-9);
		// Afterbodies longer than charted use the f_A / f_N = 2 curve
		assertEquals(NoseCylinderSupersonicLift.evaluate(2.0, 3.0, 2.0, true, 0.2)[0],
				NoseCylinderSupersonicLift.evaluate(2.0, 3.0, 5.0, true, 0.2)[0], 0.0);
	}

	private static AerodynamicForces noseForces(double mach, double afterbody) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 0.2, 0.025);
		nose.setShapeParameter(1.0);
		stage.addChild(nose);
		stage.addChild(new BodyTube(afterbody, 0.025));
		rocket.enableEvents();
		FlightConditions c = new FlightConditions(rocket.getSelectedConfiguration());
		c.setMach(mach);
		c.setAOA(0.0);
		AerodynamicForces f = new AerodynamicForces().zero();
		new SymmetricComponentCalc(nose).calculateNonaxialForces(c, Transformation.IDENTITY, f, new WarningSet());
		return f;
	}

	@Test
	public void cylinderBehindNoseCarriesSupersonicLiftOnly() {
		// Subsonic: Barrowman's CNa = 2 at the Barrowman CP, regardless of the afterbody
		AerodynamicForces sub = noseForces(0.7, 0.6);
		assertEquals(2.0, sub.getCP().getWeight(), 1e-9);
		// Supersonic: the afterbody adds lift and moves the CP aft of the nose's own CP
		AerodynamicForces shortBody = noseForces(3.0, 0.01);
		AerodynamicForces longBody = noseForces(3.0, 0.6);
		assertTrue(longBody.getCP().getWeight() > shortBody.getCP().getWeight() + 0.5,
				shortBody.getCP().getWeight() + " -> " + longBody.getCP().getWeight());
		assertTrue(longBody.getCP().getX() > sub.getCP().getX() + 0.03,
				"CP " + sub.getCP().getX() + " -> " + longBody.getCP().getX());
	}

	@Test
	public void continuousThroughSonicSpeed() {
		double prev = noseForces(0.95, 0.6).getCP().getWeight();
		for (double m = 0.96; m <= 1.6; m += 0.01) {
			double cna = noseForces(m, 0.6).getCP().getWeight();
			assertTrue(Math.abs(cna - prev) < 0.03, "step at M " + m + ": " + prev + " -> " + cna);
			prev = cna;
		}
	}
}
