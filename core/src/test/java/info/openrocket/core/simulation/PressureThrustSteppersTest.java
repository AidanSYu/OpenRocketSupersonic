package info.openrocket.core.simulation;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AblationConfig;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.models.atmosphere.AtmosphericConditions;
import info.openrocket.core.simulation.exception.SimulationException;
import info.openrocket.core.simulation.listeners.AbstractSimulationListener;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestRockets;

/**
 * Pressure thrust (p_ref - p_amb) A_e of a motor with a stated nozzle exit area: the RK4 and RK6
 * steppers apply the same law (they share AbstractSimulationStepper.calculateThrust; RK6 used to
 * leave it out), with the thrust curve referenced to the launch-site pressure (production) or to
 * sea-level standard pressure (AblationConfig.thrustCurveSeaLevelReference; RASAero II Users Manual,
 * p. 93), with which a launch from a high site starts with a positive correction.
 */
public class PressureThrustSteppersTest extends BaseTestCase {

	private static final double NOZZLE_EXIT_DIAMETER = 0.008;
	private static final double LAUNCH_ALTITUDE = 1500;

	@AfterEach
	void resetSwitches() {
		AblationConfig.reset();
	}

	/** Samples {curve thrust, stepper thrust, ambient pressure} of every thrust evaluation during the burn. */
	private static List<double[]> thrustHistory(SimulationStepperMethod method) throws SimulationException {
		Simulation sim = new Simulation(TestRockets.makeEstesAlphaIII());
		sim.setFlightConfigurationId(TestRockets.TEST_FCID_0);
		sim.getOptions().setISAAtmosphere(true);
		sim.getOptions().setLaunchAltitude(LAUNCH_ALTITUDE);
		sim.getOptions().setTimeStep(0.01);
		sim.getOptions().setMaxSimulationTime(3);
		sim.getOptions().setNozzleExitDiameterForStage(0, NOZZLE_EXIT_DIAMETER);
		SimulationStepperMethod previous = sim.getOptions().getSimulationStepperMethodChoice();
		sim.getOptions().setSimulationStepperMethodChoice(method);
		List<double[]> samples = new ArrayList<>();
		try {
			sim.simulate(new AbstractSimulationListener() {
				private double pressure = Double.NaN;

				@Override
				public AtmosphericConditions postAtmosphericModel(SimulationStatus status, AtmosphericConditions atmosphere) {
					pressure = atmosphere.getPressure();
					return atmosphere;
				}

				@Override
				public double postSimpleThrustCalculation(SimulationStatus status, double thrust) {
					double curve = 0;
					for (MotorClusterState mcs : status.getActiveMotors()) {
						curve += mcs.getThrust(status.getSimulationTime());
					}
					if (curve > 0) {
						samples.add(new double[] { curve, thrust, pressure });
					}
					return thrust;
				}
			});
		} finally {
			sim.getOptions().setSimulationStepperMethodChoice(previous);
		}
		return samples;
	}

	@Test
	void rk4AndRk6ApplyTheSamePressureThrust() throws SimulationException {
		AblationConfig.thrustCurveSeaLevelReference = true;
		double area = Math.PI * NOZZLE_EXIT_DIAMETER * NOZZLE_EXIT_DIAMETER / 4;
		for (SimulationStepperMethod method : new SimulationStepperMethod[] { SimulationStepperMethod.RK4,
				SimulationStepperMethod.RK6 }) {
			List<double[]> samples = thrustHistory(method);
			assertTrue(samples.size() > 20, "test premise: " + method + " samples the burn");
			for (double[] s : samples) {
				double expected = s[0] + (AbstractSimulationStepper.THRUST_CURVE_REFERENCE_PRESSURE - s[2]) * area;
				assertEquals(expected, s[1], 1e-9 * expected, method + " thrust at p = " + s[2]);
			}
			// launched 1500 m up, the first evaluation already carries (p_SL - p_site) A_e > 0
			double[] first = samples.get(0);
			double sitePressure = first[2];
			assertTrue(sitePressure < 0.9 * AbstractSimulationStepper.THRUST_CURVE_REFERENCE_PRESSURE);
			assertEquals((AbstractSimulationStepper.THRUST_CURVE_REFERENCE_PRESSURE - sitePressure) * area,
					first[1] - first[0], 1e-9, method + " liftoff correction");
		}
	}

	/** The production reference: the launch-site pressure, so the correction is zero on the pad. */
	@Test
	void launchSiteReferenceInBothSteppers() throws SimulationException {
		AblationConfig.thrustCurveSeaLevelReference = false;
		double area = Math.PI * NOZZLE_EXIT_DIAMETER * NOZZLE_EXIT_DIAMETER / 4;
		for (SimulationStepperMethod method : new SimulationStepperMethod[] { SimulationStepperMethod.RK4,
				SimulationStepperMethod.RK6 }) {
			List<double[]> samples = thrustHistory(method);
			double sitePressure = samples.get(0)[2];
			assertEquals(samples.get(0)[0], samples.get(0)[1], 1e-12, method + " no correction at the site");
			for (double[] s : samples) {
				assertEquals(s[0] + (sitePressure - s[2]) * area, s[1], 1e-9 * s[1], method.toString());
			}
		}
	}
}
