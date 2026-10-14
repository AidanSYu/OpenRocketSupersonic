package info.openrocket.core.simulation;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.util.BaseTestCase;

/**
 * Rotational-dynamics helpers shared by the RK4 and RK6 steppers: the Magnus side force, the
 * decay rate of the linear damping and the time step it imposes.
 */
public class RotationalDynamicsTest extends BaseTestCase {

	private static FlightConditions conditions(double rollRate) {
		FlightConditions c = new FlightConditions(null);
		c.setRefLength(0.1);
		c.setMach(0.5);
		c.setAOA(Math.toRadians(4));
		c.setRollRate(rollRate);
		return c;
	}

	@Test
	public void magnusSideForceVanishesWithoutSpin() {
		AerodynamicForces forces = new AerodynamicForces().zero();
		forces.setCyPa(-1.5);
		assertEquals(0.0, AbstractSimulationStepper.magnusSideForce(forces, conditions(0.0), 1.0e4), 0.0);

		FlightConditions spinning = conditions(20.0);
		double force = AbstractSimulationStepper.magnusSideForce(forces, spinning, 1.0e4);
		double pHat = 20.0 * 0.1 / (2 * spinning.getVelocity());
		assertEquals(-1.5 * pHat * Math.sin(Math.toRadians(4)) * 1.0e4 * spinning.getRefArea(), force, 1e-12);
		assertEquals(-force, AbstractSimulationStepper.magnusSideForce(forces, conditions(-20.0), 1.0e4), 1e-12,
				"the Magnus force reverses with the spin");
	}

	@Test
	public void dampingDecayRateAndTimeStepLimit() {
		FlightConditions c = conditions(0.0);
		AerodynamicForces forces = new AerodynamicForces().zero();
		forces.setCmq(-100);
		forces.setCmAlphaDot(-40);
		double dynP = 2.0e4;
		double inertia = 0.5;
		double expected = 140 * dynP * c.getRefArea() * 0.1 * 0.1 / (2 * c.getVelocity() * inertia);
		double rate = AbstractSimulationStepper.dampingDecayRate(forces, c, dynP, inertia);
		assertEquals(expected, rate, 1e-12 * expected);

		AbstractSimulationStepper.DataStore store = new AbstractSimulationStepper.DataStore();
		store.dampingDecayRate = rate;
		assertEquals(AbstractSimulationStepper.DAMPING_STEP_LIMIT / rate,
				AbstractSimulationStepper.rotationalTimeStepLimit(store, 1.0), 1e-12);

		// No derivative: no damping-imposed step limit
		forces.setCmq(0);
		forces.setCmAlphaDot(0);
		assertEquals(0.0, AbstractSimulationStepper.dampingDecayRate(forces, c, dynP, inertia), 0.0);
		store.dampingDecayRate = 0;
		assertTrue(AbstractSimulationStepper.rotationalTimeStepLimit(store, 1.0) == Double.MAX_VALUE);
	}
}
