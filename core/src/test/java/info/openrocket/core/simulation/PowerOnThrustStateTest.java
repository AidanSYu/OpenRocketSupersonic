package info.openrocket.core.simulation;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.simulation.exception.SimulationException;
import info.openrocket.core.simulation.listeners.AbstractSimulationListener;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestRockets;

/**
 * The simulation tells the drag model whether a motor is burning (thrust level) and how large
 * its nozzle exit is relative to the base (nozzle area ratio), for the power-on base drag.
 */
public class PowerOnThrustStateTest extends BaseTestCase {

	private static final double NOZZLE_EXIT_DIAMETER = 0.008;

	/** Records the flight conditions and the forces of every aerodynamic calculation. */
	private static class RecordingCalculator extends BarrowmanCalculator {
		final List<double[]> thrustState = new ArrayList<>();
		final Set<Double> cmq = new HashSet<>();
		FlightDataBranch branch;

		@Override
		public AerodynamicForces getAerodynamicForces(FlightConfiguration configuration, FlightConditions conditions,
													  WarningSet warnings) {
			thrustState.add(new double[] { conditions.getThrustLevel(), conditions.getNozzleAreaRatio() });
			AerodynamicForces forces = super.getAerodynamicForces(configuration, conditions, warnings);
			cmq.add(forces.getPitchDampingDerivative());
			return forces;
		}
	}

	private static RecordingCalculator simulate(Rocket rocket, double nozzleExitDiameter) throws SimulationException {
		Simulation sim = new Simulation(rocket);
		sim.setFlightConfigurationId(TestRockets.TEST_FCID_0);
		sim.getOptions().setISAAtmosphere(true);
		sim.getOptions().setTimeStep(0.05);
		sim.getOptions().setMaxSimulationTime(4);
		sim.getOptions().setNozzleExitDiameterForStage(0, nozzleExitDiameter);

		RecordingCalculator calculator = new RecordingCalculator();
		sim.simulate(new AbstractSimulationListener() {
			@Override
			public void startSimulation(SimulationStatus status) {
				status.getSimulationConditions().setAerodynamicCalculator(calculator);
			}
		});
		calculator.branch = sim.getSimulatedData().getBranch(0);
		return calculator;
	}

	private static double aftRadius(Rocket rocket) {
		double radius = 0;
		for (RocketComponent c : rocket) {
			if (c instanceof BodyTube) {
				radius = ((BodyTube) c).getAftRadius();
			}
		}
		return radius;
	}

	@Test
	public void burningMotorSetsThrustLevelAndAreaRatio() throws SimulationException {
		Rocket rocket = TestRockets.makeEstesAlphaIII();
		RecordingCalculator calc = simulate(rocket, NOZZLE_EXIT_DIAMETER);
		double expectedRatio = Math.pow(NOZZLE_EXIT_DIAMETER / 2, 2) / Math.pow(aftRadius(rocket), 2);

		boolean fullThrust = false;
		boolean coast = false;
		for (double[] state : calc.thrustState) {
			double level = state[0];
			double ratio = state[1];
			assertTrue(level >= 0 && level <= 1, "thrust level must be in [0, 1]: " + level);
			if (level > 0) {
				assertEquals(expectedRatio, ratio, 1e-12, "area ratio = nozzle exit area / aft base area");
			} else {
				assertTrue(Double.isNaN(ratio), "no nozzle area ratio without thrust");
			}
			fullThrust |= level == 1;
			coast |= level == 0;
		}
		assertTrue(fullThrust, "the thrust level must reach 1 during the sustained burn");
		assertTrue(coast, "the thrust level must be 0 after burnout");
	}

	@Test
	public void unknownNozzleLeavesAreaRatioUnknown() throws SimulationException {
		RecordingCalculator calc = simulate(TestRockets.makeEstesAlphaIII(), Double.NaN);
		boolean burning = false;
		for (double[] state : calc.thrustState) {
			burning |= state[0] > 0;
			assertTrue(Double.isNaN(state[1]), "the area ratio is unknown without a nozzle exit diameter");
		}
		assertTrue(burning, "the thrust level must be set while the motor burns");
	}

	@Test
	public void pitchDampingDerivativeIsCmqPlusCmAlphaDot() throws SimulationException {
		RecordingCalculator calc = simulate(TestRockets.makeEstesAlphaIII(), Double.NaN);
		List<Double> stored = calc.branch.get(FlightDataType.TYPE_PITCH_DAMPING_DERIVATIVE);
		boolean finite = false;
		for (Double value : stored) {
			if (value == null || Double.isNaN(value)) {
				continue;
			}
			finite = true;
			assertTrue(calc.cmq.contains(value), "stored pitch damping derivative must be the calculator's Cmq + CmAlphaDot: " + value);
		}
		assertTrue(finite, "test premise: Cmq is computed during the flight");
		assertFalse(calc.branch.get(FlightDataType.TYPE_MAGNUS_SIDE_FORCE).isEmpty(), "the Magnus side force slope is stored");
	}
}
