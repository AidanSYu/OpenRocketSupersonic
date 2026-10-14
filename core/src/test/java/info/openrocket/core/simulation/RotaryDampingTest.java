package info.openrocket.core.simulation;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.BarrowmanStabilityCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.Parachute;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.simulation.exception.SimulationException;
import info.openrocket.core.simulation.listeners.AbstractSimulationListener;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.TestRockets;

/**
 * The pitch/yaw damping applied in flight: the linear model (Cmq + Cm_alpha-dot) q d / (2V)
 * about the CG, the quadratic heuristic only where no derivative is defined, the stepper's
 * handling of damping too stiff for the time step, and the damping flight data.
 */
public class RotaryDampingTest extends BaseTestCase {

	private static Simulation alphaSimulation() {
		Rocket rocket = TestRockets.makeEstesAlphaIII();
		Simulation sim = new Simulation(rocket);
		sim.setFlightConfigurationId(TestRockets.TEST_FCID_0);
		sim.getOptions().setISAAtmosphere(true);
		sim.getOptions().setTimeStep(0.05);
		sim.getOptions().setWindSpeedAverage(2.0);
		sim.getOptions().setRandomSeed(20261014);
		return sim;
	}

	/** Index range of the powered and coasting ascent, off the rod and up to apogee */
	private static int[] ascent(FlightDataBranch branch) {
		List<Double> alt = branch.get(FlightDataType.TYPE_ALTITUDE);
		List<Double> cp = branch.get(FlightDataType.TYPE_CP_LOCATION);
		int apogee = 0;
		for (int i = 0; i < alt.size(); i++) {
			if (alt.get(i) > alt.get(apogee)) {
				apogee = i;
			}
		}
		int start = 0;
		while (start < apogee && Double.isNaN(cp.get(start))) {
			start++;
		}
		return new int[] { start, apogee };
	}

	/**
	 * Checks moment = -derivative * rate * d / (2V) on the recorded ascent, for pitch and yaw.
	 *
	 * @return the number of rows checked
	 */
	private static int assertMomentMatchesRecordedDerivative(FlightDataBranch b) {
		List<Double> pitchMoment = b.get(FlightDataType.TYPE_PITCH_DAMPING_MOMENT_COEFF);
		List<Double> yawMoment = b.get(FlightDataType.TYPE_YAW_DAMPING_MOMENT_COEFF);
		List<Double> derivative = b.get(FlightDataType.TYPE_PITCH_DAMPING_DERIVATIVE);
		List<Double> pitchRate = b.get(FlightDataType.TYPE_PITCH_RATE);
		List<Double> yawRate = b.get(FlightDataType.TYPE_YAW_RATE);
		List<Double> mach = b.get(FlightDataType.TYPE_MACH_NUMBER);
		List<Double> soundSpeed = b.get(FlightDataType.TYPE_SPEED_OF_SOUND);
		List<Double> refLength = b.get(FlightDataType.TYPE_REFERENCE_LENGTH);

		int[] range = ascent(b);
		int checked = 0;
		for (int i = range[0]; i < range[1]; i++) {
			double airspeed = mach.get(i) * soundSpeed.get(i);
			// Rows added at flight events carry no aerodynamic data
			if (airspeed < 10 || Double.isNaN(b.get(FlightDataType.TYPE_AOA).get(i))) {
				continue;
			}
			double d = derivative.get(i);
			assertTrue(d < 0, "a damping derivative is defined and damping at index " + i);
			double perRate = -d * refLength.get(i) / (2 * airspeed);
			assertEquals(perRate * pitchRate.get(i), pitchMoment.get(i), 1e-9 * Math.abs(perRate) + 1e-12,
					"pitch damping moment = -(Cmq + Cm_alpha-dot) q d / 2V");
			assertEquals(perRate * yawRate.get(i), yawMoment.get(i), 1e-9 * Math.abs(perRate) + 1e-12,
					"yaw damping moment = -(Cmq + Cm_alpha-dot) r d / 2V");
			checked++;
		}
		return checked;
	}

	@Test
	public void flightDampingIsLinearInTheBodyRates() throws SimulationException {
		Simulation sim = alphaSimulation();
		sim.simulate();
		FlightDataBranch b = sim.getSimulatedData().getBranch(0);
		assertTrue(assertMomentMatchesRecordedDerivative(b) > 20, "test premise: the ascent was sampled");
	}

	@Test
	public void flightDampingDerivativeIsTakenAboutTheCG() throws SimulationException {
		Simulation sim = alphaSimulation();
		sim.simulate();
		FlightDataBranch b = sim.getSimulatedData().getBranch(0);
		int[] range = ascent(b);
		int i = (range[0] + range[1]) / 2;
		double mach = b.get(FlightDataType.TYPE_MACH_NUMBER).get(i);
		double cg = b.get(FlightDataType.TYPE_CG_LOCATION).get(i);
		double recorded = b.get(FlightDataType.TYPE_PITCH_DAMPING_DERIVATIVE).get(i);

		FlightConfiguration config = sim.getRocket().getFlightConfiguration(TestRockets.TEST_FCID_0);
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(mach);
		conditions.setAOA(b.get(FlightDataType.TYPE_AOA).get(i));
		conditions.setPitchCenter(new Coordinate(cg));
		double aboutCG = new BarrowmanCalculator().getAerodynamicForces(config, conditions, new WarningSet())
				.getPitchDampingDerivative();
		conditions.setPitchCenter(Coordinate.NUL);
		double aboutNose = new BarrowmanCalculator().getAerodynamicForces(config, conditions, new WarningSet())
				.getPitchDampingDerivative();

		assertTrue(Math.abs(aboutNose / aboutCG) > 1.5, "test premise: the reference point matters");
		assertEquals(aboutCG, recorded, 0.02 * Math.abs(aboutCG), "damping derivative about the CG");
	}

	@Test
	public void heuristicStandsInOnlyWithoutADerivative() {
		Rocket rocket = TestRockets.makeEstesAlphaIII();
		FlightConfiguration config = rocket.getFlightConfiguration(TestRockets.TEST_FCID_0);
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(0.2);
		conditions.setAOA(Math.toRadians(2));
		conditions.setPitchCenter(new Coordinate(0.15));
		BarrowmanCalculator calc = new BarrowmanCalculator();
		BarrowmanStabilityCalculator stability = new BarrowmanStabilityCalculator();

		double[] linear = new double[2];
		double[] heuristic = new double[2];
		double[] rates = { 0.2, 0.4 };
		for (int k = 0; k < rates.length; k++) {
			conditions.setPitchRate(rates[k]);
			AerodynamicForces forces = calc.getAerodynamicForces(config, conditions, new WarningSet());
			linear[k] = forces.getPitchDampingMoment();

			// No derivative defined: the quadratic heuristic stands in
			forces.setCmq(0);
			forces.setCmAlphaDot(0);
			forces.setCm(1.0);
			stability.calculateDampingMoments(config, conditions, forces);
			heuristic[k] = forces.getPitchDampingMoment();
		}
		assertEquals(2.0, linear[1] / linear[0], 1e-9, "linear damping doubles with the rate");
		assertEquals(4.0, heuristic[1] / heuristic[0], 1e-9, "the heuristic fallback is quadratic in the rate");
	}

	/**
	 * Damping derivative so large that the rate would decay within a fraction of the smallest
	 * time step, as for a light separated stage with large fins.
	 */
	private static final double STIFF_DERIVATIVE = -2.0e6;

	@Test
	public void dampingStifferThanTheTimeStepStaysBounded() throws SimulationException {
		Rocket rocket = TestRockets.makeEstesAlphaIII();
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
		sim.getOptions().setWindSpeedAverage(2.0);
		sim.getOptions().setRandomSeed(20261014);
		sim.simulate(new AbstractSimulationListener() {
			@Override
			public AerodynamicForces postAerodynamicCalculation(SimulationStatus status, AerodynamicForces forces) {
				// Rescale the damping the calculator applied to Cm and Cyaw to the stiff derivative
				double velocity = Math.hypot(status.getRocketVelocity().getX(), Math.hypot(
						status.getRocketVelocity().getY(), status.getRocketVelocity().getZ()));
				if (!(velocity > 1) || !(forces.getPitchDampingDerivative() < 0)) {
					return forces;
				}
				double scale = STIFF_DERIVATIVE / forces.getPitchDampingDerivative();
				forces.setCm(forces.getCm() + forces.getPitchDampingMoment() * (1 - scale));
				forces.setCyaw(forces.getCyaw() - forces.getYawDampingMoment() * (1 - scale));
				forces.setPitchDampingMoment(forces.getPitchDampingMoment() * scale);
				forces.setYawDampingMoment(forces.getYawDampingMoment() * scale);
				forces.setCmq(STIFF_DERIVATIVE);
				forces.setCmAlphaDot(0);
				return forces;
			}
		});

		FlightDataBranch b = sim.getSimulatedData().getBranch(0);
		assertFalse(sim.hasErrors(), "simulation completes");
		assertTrue(b.getLastEvent(FlightEvent.Type.GROUND_HIT) != null, "the rocket lands");
		List<Double> pitchRate = b.get(FlightDataType.TYPE_PITCH_RATE);
		for (Double q : pitchRate) {
			assertTrue(Double.isNaN(q) || Math.abs(q) < 50, "pitch rate stays bounded, was " + q);
		}

		// The recorded derivative is the one applied: capped below the imposed one, and
		// consistent with the recorded (capped) moments
		int[] range = ascent(b);
		boolean capped = false;
		for (int i = range[0]; i < range[1]; i++) {
			double d = b.get(FlightDataType.TYPE_PITCH_DAMPING_DERIVATIVE).get(i);
			capped |= d < 0 && Math.abs(d) < 0.5 * Math.abs(STIFF_DERIVATIVE);
		}
		assertTrue(capped, "test premise: the stepper capped the stiff damping");
		assertTrue(assertMomentMatchesRecordedDerivative(b) > 20, "test premise: the ascent was sampled");
	}
}
