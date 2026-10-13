package info.openrocket.swing.gui.scalefigure;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AerodynamicCalculator;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.util.CoordinateIF;
import info.openrocket.core.util.TestRockets;
import info.openrocket.swing.util.BaseTestCase;

/**
 * The design view shows the worst-case CP over all roll angles, which differs from the CP at
 * zero roll for rockets with one or two fins per set (canards, wings). Its faster sweep must give
 * the same result as {@link AerodynamicCalculator#getWorstCP}.
 */
public class RocketPanelWorstCPTest extends BaseTestCase {

	private static FinSet finsOf(Rocket rocket) {
		for (RocketComponent c : rocket) {
			if (c instanceof FinSet) {
				return (FinSet) c;
			}
		}
		throw new IllegalStateException("no fin set");
	}

	/** Two main fins plus a single canard at another roll angle: CP depends on the roll angle. */
	private static Rocket twoFinRocketWithCanard() {
		Rocket rocket = TestRockets.makeEstesAlphaIII();
		FinSet fins = finsOf(rocket);
		fins.setFinCount(2);
		BodyTube body = (BodyTube) fins.getParent();
		TrapezoidFinSet canard = new TrapezoidFinSet(1, 0.03, 0.02, 0.01, 0.025);
		canard.setAxialOffset(0.05);
		canard.setBaseRotation(Math.toRadians(35));
		body.addChild(canard);
		return rocket;
	}

	private static FlightConditions conditions(FlightConfiguration config) {
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(0.3);
		conditions.setAOA(0);
		return conditions;
	}

	private static void assertSameAsGetWorstCP(Rocket rocket) throws InterruptedException {
		FlightConfiguration config = rocket.getSelectedConfiguration();

		FlightConditions reference = conditions(config);
		CoordinateIF expected = new BarrowmanCalculator().getWorstCP(config, reference, new WarningSet());

		FlightConditions fast = conditions(config);
		CoordinateIF actual = RocketPanel.computeWorstCP(new BarrowmanCalculator(), config, fast, new WarningSet());

		assertEquals(expected.getX(), actual.getX(), 1e-12, "worst-case CP position");
		assertEquals(expected.getWeight(), actual.getWeight(), 1e-12, "worst-case CNa");
	}

	@Test
	public void threeOrMoreFinsNeedNoSweep() throws InterruptedException {
		Rocket rocket = TestRockets.makeEstesAlphaIII();
		assertTrue(finsOf(rocket).getFinCount() >= 3, "test premise");
		assertFalse(RocketPanel.hasRollDependentFins(rocket.getSelectedConfiguration()));
		assertSameAsGetWorstCP(rocket);
	}

	@Test
	public void canardsAndTwoFinsMatchFullSweep() throws InterruptedException {
		Rocket rocket = twoFinRocketWithCanard();
		FlightConfiguration config = rocket.getSelectedConfiguration();
		assertTrue(RocketPanel.hasRollDependentFins(config));

		// Test premise: the CP at zero roll is not the worst case for this rocket
		FlightConditions zeroRoll = conditions(config);
		zeroRoll.setTheta(0);
		CoordinateIF cpAtZero = new BarrowmanCalculator().getCP(config, zeroRoll, new WarningSet());
		CoordinateIF worst = new BarrowmanCalculator().getWorstCP(config, conditions(config), new WarningSet());
		assertTrue(worst.getX() < cpAtZero.getX() - 1e-6, "worst-case CP must lie ahead of the zero-roll CP");

		assertSameAsGetWorstCP(rocket);
	}
}
