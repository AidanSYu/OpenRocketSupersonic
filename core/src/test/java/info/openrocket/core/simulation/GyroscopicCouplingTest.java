package info.openrocket.core.simulation;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.rocketcomponent.Parachute;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.simulation.exception.SimulationException;
import info.openrocket.core.simulation.listeners.AbstractSimulationListener;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.CoordinateIF;
import info.openrocket.core.util.TestRockets;

/**
 * Without external moments the angular momentum of a spinning, coning rocket is conserved; the
 * gyroscopic term of Euler's equations is what keeps it so. The term used to be switched on
 * abruptly at a dynamic pressure of 500 Pa, a discontinuity inside the RK4 stages; it is now
 * faded in continuously.
 */
public class GyroscopicCouplingTest extends BaseTestCase {

	private static final double SPIN_TIME = 2.5;		// after burnout
	private static final double END_TIME = 4.5;
	private static final double ROLL_RATE = 20;			// rad/s
	private static final double TRANSVERSE_RATE = 1;	// rad/s

	/** Zeroes all aerodynamic forces and moments once the rocket has been spun up. */
	private static class TorqueFreeSpin extends AbstractSimulationListener {
		private boolean spun = false;
		private final List<CoordinateIF> angularMomentum = new ArrayList<>();

		@Override
		public boolean preStep(SimulationStatus status) {
			if (!spun && status.getSimulationTime() >= SPIN_TIME) {
				CoordinateIF axis = status.getRocketOrientationQuaternion().rotate(Coordinate.Z_UNIT);
				CoordinateIF transverse = axis.cross(Coordinate.X_UNIT).normalize();
				status.setRocketRotationVelocity(transverse.multiply(TRANSVERSE_RATE).add(axis.multiply(ROLL_RATE)));
				// Fast enough that the gyroscopic term is fully applied throughout
				status.setRocketVelocity(new Coordinate(0, 0, 150));
				spun = true;
			}
			return true;
		}

		@Override
		public AerodynamicForces postAerodynamicCalculation(SimulationStatus status, AerodynamicForces forces) {
			return spun ? forces.clone().zero() : forces;
		}

		@Override
		public void postStep(SimulationStatus status) {
			if (!spun) {
				return;
			}
			FlightDataBranch branch = status.getFlightDataBranch();
			double iLong = branch.getLast(FlightDataType.TYPE_LONGITUDINAL_INERTIA);
			double iRoll = branch.getLast(FlightDataType.TYPE_ROTATIONAL_INERTIA);
			CoordinateIF omega = status.getRocketRotationVelocity();
			CoordinateIF axis = status.getRocketOrientationQuaternion().rotate(Coordinate.Z_UNIT);
			// L = I_long * omega + (I_roll - I_long) * (omega . a) a for an axisymmetric body
			angularMomentum.add(omega.multiply(iLong).add(axis.multiply((iRoll - iLong) * omega.dot(axis))));
		}
	}

	@Test
	public void angularMomentumIsConservedWithoutMoments() throws SimulationException {
		Rocket rocket = TestRockets.makeEstesAlphaIII();
		// Keep the simulation on the RK4 stepper: no recovery device deployment
		for (RocketComponent c : rocket) {
			if (c instanceof Parachute) {
				c.getParent().removeChild(c);
				break;
			}
		}

		Simulation sim = new Simulation(rocket);
		sim.setFlightConfigurationId(TestRockets.TEST_FCID_0);
		sim.getOptions().setISAAtmosphere(true);
		sim.getOptions().setTimeStep(0.05);
		sim.getOptions().setMaxSimulationTime(END_TIME);

		TorqueFreeSpin listener = new TorqueFreeSpin();
		sim.simulate(listener);

		List<CoordinateIF> momentum = listener.angularMomentum;
		assertTrue(momentum.size() > 10, "test premise: the torque-free phase was simulated");
		CoordinateIF initial = momentum.get(0);
		double maxDeviation = 0;
		for (CoordinateIF l : momentum) {
			maxDeviation = Math.max(maxDeviation, l.sub(initial).length());
		}
		double relative = maxDeviation / initial.length();
		// About 1e-3 remains from the step size of the orientation update; without the gyroscopic
		// term the drift is of order 1.
		assertTrue(relative < 1e-2, "angular momentum must be conserved without moments, relative drift " + relative);
	}

	@Test
	public void gyroscopicTermIsContinuousInDynamicPressure() {
		// Former switch point: the weight jumped from 0 to 1 at 500 Pa
		assertEquals(RK4SimulationStepper.gyroscopicWeight(500 - 1e-6), RK4SimulationStepper.gyroscopicWeight(500 + 1e-6), 1e-9);
		assertEquals(0.0, RK4SimulationStepper.gyroscopicWeight(400), 0.0);
		assertEquals(0.5, RK4SimulationStepper.gyroscopicWeight(750), 1e-12);
		assertEquals(1.0, RK4SimulationStepper.gyroscopicWeight(2000), 0.0);
		// Continuous slope at both ends of the fade
		double h = 1e-3;
		assertEquals(0.0, (RK4SimulationStepper.gyroscopicWeight(500 + h) - RK4SimulationStepper.gyroscopicWeight(500)) / h, 1e-5);
		assertEquals(0.0, (RK4SimulationStepper.gyroscopicWeight(1000) - RK4SimulationStepper.gyroscopicWeight(1000 - h)) / h, 1e-5);
	}
}
