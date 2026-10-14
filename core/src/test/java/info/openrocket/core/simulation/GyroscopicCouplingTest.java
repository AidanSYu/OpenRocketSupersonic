package info.openrocket.core.simulation;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.rocketcomponent.FinSet;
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
 * gyroscopic term of Euler's equations is what keeps it so. The term is applied at every dynamic
 * pressure: it used to be faded out below 1000 Pa, so slow flight and descent did not conserve
 * angular momentum.
 */
public class GyroscopicCouplingTest extends BaseTestCase {

	private static final double SPIN_TIME = 2.5;		// after burnout
	private static final double END_TIME = 4.5;
	private static final double ROLL_RATE = 20;			// rad/s
	private static final double TRANSVERSE_RATE = 1;	// rad/s

	/** Zeroes all aerodynamic forces and moments once the rocket has been spun up. */
	private static class TorqueFreeSpin extends AbstractSimulationListener {
		private final double speed;
		private boolean spun = false;
		private final List<CoordinateIF> angularMomentum = new ArrayList<>();

		TorqueFreeSpin(double speed) {
			this.speed = speed;
		}

		@Override
		public boolean preStep(SimulationStatus status) {
			if (!spun && status.getSimulationTime() >= SPIN_TIME) {
				CoordinateIF axis = status.getRocketOrientationQuaternion().rotate(Coordinate.Z_UNIT);
				CoordinateIF transverse = axis.cross(Coordinate.X_UNIT).normalize();
				status.setRocketRotationVelocity(transverse.multiply(TRANSVERSE_RATE).add(axis.multiply(ROLL_RATE)));
				status.setRocketVelocity(new Coordinate(0, 0, speed));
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
		// Dynamic pressure about 13 kPa
		assertAngularMomentumConserved(150);
	}

	@Test
	public void angularMomentumIsConservedAtLowDynamicPressure() throws SimulationException {
		// Dynamic pressure about 140 Pa, as in a slow descent
		assertAngularMomentumConserved(15);
	}

	private static void assertAngularMomentumConserved(double speed) throws SimulationException {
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

		TorqueFreeSpin listener = new TorqueFreeSpin(speed);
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
		assertTrue(relative < 1e-2, "angular momentum must be conserved without moments at " + speed
				+ " m/s, relative drift " + relative);
	}

	@Test
	public void spinningBallisticDescentStaysBounded() throws SimulationException {
		// Canted fins spin the rocket up; without a parachute it coasts over and falls on the
		// RK4 stepper to the ground, through low dynamic pressure at high angle of attack.
		Rocket rocket = TestRockets.makeEstesAlphaIII();
		for (RocketComponent c : rocket) {
			if (c instanceof Parachute) {
				c.getParent().removeChild(c);
				break;
			}
		}
		for (RocketComponent c : rocket) {
			if (c instanceof FinSet) {
				((FinSet) c).setCantAngle(Math.toRadians(3));
			}
		}
		Simulation sim = new Simulation(rocket);
		sim.setFlightConfigurationId(TestRockets.TEST_FCID_0);
		sim.getOptions().setISAAtmosphere(true);
		sim.getOptions().setTimeStep(0.05);
		sim.getOptions().setWindSpeedAverage(3.0);
		sim.getOptions().setRandomSeed(20261014);
		sim.simulate();

		FlightDataBranch b = sim.getSimulatedData().getBranch(0);
		assertTrue(b.getLastEvent(FlightEvent.Type.GROUND_HIT) != null, "the rocket lands");
		List<Double> roll = b.get(FlightDataType.TYPE_ROLL_RATE);
		List<Double> pitch = b.get(FlightDataType.TYPE_PITCH_RATE);
		List<Double> yaw = b.get(FlightDataType.TYPE_YAW_RATE);
		double maxRoll = 0;
		double maxLateral = 0;
		for (int i = 0; i < roll.size(); i++) {
			if (!Double.isNaN(roll.get(i))) {
				maxRoll = Math.max(maxRoll, Math.abs(roll.get(i)));
			}
			if (!Double.isNaN(pitch.get(i)) && !Double.isNaN(yaw.get(i))) {
				maxLateral = Math.max(maxLateral, Math.hypot(pitch.get(i), yaw.get(i)));
			}
		}
		assertTrue(maxRoll > 10, "test premise: the rocket spins, max roll rate " + maxRoll);
		// A flat spin driven without bound would reach hundreds of rad/s
		assertTrue(maxLateral < 30, "pitch/yaw rates stay bounded through descent, max " + maxLateral);
	}
}
