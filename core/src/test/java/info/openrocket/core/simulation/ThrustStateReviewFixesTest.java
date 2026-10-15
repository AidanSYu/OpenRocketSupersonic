package info.openrocket.core.simulation;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.motor.MotorConfiguration;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.MotorMount;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.simulation.exception.SimulationException;
import info.openrocket.core.simulation.listeners.AbstractSimulationListener;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestRockets;

/**
 * Power-on thrust state from the pre-release review: both Runge-Kutta steppers fill it in,
 * the thrust level is 1 whenever the jet is present, and only core motors count.
 */
public class ThrustStateReviewFixesTest extends BaseTestCase {

	/** One sample per aerodynamic calculation: thrust level, nozzle ratio, core thrust, avg and max thrust. */
	private static final class Recorder extends BarrowmanCalculator {
		final List<double[]> samples = new ArrayList<>();

		@Override
		public AerodynamicForces getAerodynamicForces(FlightConfiguration configuration, FlightConditions conditions,
				WarningSet warnings) {
			samples.add(new double[] { conditions.getThrustLevel(), conditions.getNozzleAreaRatio(), 0, 0, 0 });
			return super.getAerodynamicForces(configuration, conditions, warnings);
		}
	}

	private static Recorder simulate(Rocket rocket, SimulationStepperMethod method) throws SimulationException {
		Simulation sim = new Simulation(rocket);
		sim.setFlightConfigurationId(TestRockets.TEST_FCID_0);
		sim.getOptions().setISAAtmosphere(true);
		sim.getOptions().setTimeStep(0.01);
		sim.getOptions().setMaxSimulationTime(3);
		sim.getOptions().setNozzleExitDiameterForStage(0, 0.008);
		SimulationStepperMethod previous = sim.getOptions().getSimulationStepperMethodChoice();
		sim.getOptions().setSimulationStepperMethodChoice(method);
		Recorder recorder = new Recorder();
		try {
			sim.simulate(new AbstractSimulationListener() {
				@Override
				public void startSimulation(SimulationStatus status) {
					status.getSimulationConditions().setAerodynamicCalculator(recorder);
				}

				@Override
				public AerodynamicForces postAerodynamicCalculation(SimulationStatus status, AerodynamicForces forces) {
					double thrust = 0;
					double average = 0;
					double max = 0;
					for (MotorClusterState mcs : status.getActiveMotors()) {
						double t = mcs.getThrust(status.getSimulationTime());
						if (t > 0) {
							thrust += t;
							average += mcs.getMotorCount() * mcs.getMotor().getAverageThrustEstimate();
							max += mcs.getMotorCount() * mcs.getMotor().getMaxThrustEstimate();
						}
					}
					double[] last = recorder.samples.get(recorder.samples.size() - 1);
					last[2] = thrust;
					last[3] = average;
					last[4] = max;
					return forces;
				}
			});
		} finally {
			sim.getOptions().setSimulationStepperMethodChoice(previous);
		}
		return recorder;
	}

	@Test
	public void rk6FillsInThePowerOnThrustState() throws SimulationException {
		Recorder rk4 = simulate(TestRockets.makeEstesAlphaIII(), SimulationStepperMethod.RK4);
		Recorder rk6 = simulate(TestRockets.makeEstesAlphaIII(), SimulationStepperMethod.RK6);
		double ratio4 = Double.NaN;
		for (double[] s : rk4.samples) {
			if (s[0] > 0) {
				ratio4 = s[1];
			}
		}
		boolean powered6 = false;
		for (double[] s : rk6.samples) {
			if (s[2] >= AbstractSimulationStepper.FULL_JET_THRUST_FRACTION * s[4] && s[4] > 0) {
				// Before the fix RK6 left the thrust level at its default 0 during the burn.
				assertEquals(1.0, s[0], 0.0, "RK6 thrust level during the burn");
				assertEquals(ratio4, s[1], 1e-12, "RK6 nozzle area ratio equals RK4's");
				powered6 = true;
			}
		}
		assertTrue(powered6, "test premise: RK6 samples the burn");
	}

	@Test
	public void thrustLevelIsOneWhileTheJetIsPresent() throws SimulationException {
		Recorder rk4 = simulate(TestRockets.makeEstesAlphaIII(), SimulationStepperMethod.RK4);
		boolean belowAverage = false;
		for (double[] s : rk4.samples) {
			if (s[4] > 0 && s[2] >= AbstractSimulationStepper.FULL_JET_THRUST_FRACTION * s[4]) {
				assertEquals(1.0, s[0], 0.0, "thrust level with thrust " + s[2] + " N");
				belowAverage |= s[2] < 0.9 * s[3];
			}
			assertTrue(s[0] >= 0 && s[0] <= 1);
		}
		// Before the fix the level was thrust / average thrust, so these samples were below 1.
		assertTrue(belowAverage, "test premise: part of the burn is below the average thrust");
	}

	private static MotorMount mountOf(Rocket rocket, String name) {
		for (RocketComponent c : rocket) {
			if (c instanceof MotorMount && c.getName().equals(name)) {
				return (MotorMount) c;
			}
		}
		throw new AssertionError("no motor mount " + name);
	}

	@Test
	public void onlyCoreMotorsCountForTheCoreBase() {
		Rocket rocket = TestRockets.makeFalcon9Heavy();
		var fcid = rocket.getSelectedConfiguration().getFlightConfigurationID();
		MotorMount booster = mountOf(rocket, "Booster Motor Tubes");
		MotorConfiguration boosterConfig = booster.getMotorConfig(fcid);
		assertFalse(AbstractSimulationStepper.isCoreMount(new MotorClusterState(boosterConfig)),
				"a strap-on booster's motors do not fill the core base");

		for (RocketComponent c : rocket) {
			if (c instanceof MotorMount mount && mount != booster && mount.isMotorMount()
					&& mount.getMotorConfig(fcid).getMotor() != null) {
				assertTrue(AbstractSimulationStepper.isCoreMount(new MotorClusterState(mount.getMotorConfig(fcid))),
						"core motor " + c.getName());
			}
		}

		Rocket inline = TestRockets.makeEstesAlphaIIIwithInlinePod();
		var inlineFcid = TestRockets.TEST_FCID_0;
		int inlineMotors = 0;
		for (RocketComponent c : inline) {
			if (c instanceof MotorMount mount && mount.isMotorMount()
					&& mount.getMotorConfig(inlineFcid).getMotor() != null) {
				assertTrue(AbstractSimulationStepper.isCoreMount(new MotorClusterState(mount.getMotorConfig(inlineFcid))),
						"a motor in a coaxial pod fills the core base");
				inlineMotors++;
			}
		}
		assertTrue(inlineMotors > 0, "test premise: the inline-pod rocket has a motor");
	}
}
