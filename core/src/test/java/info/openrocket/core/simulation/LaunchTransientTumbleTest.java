package info.openrocket.core.simulation;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import info.openrocket.core.document.Simulation;
import info.openrocket.core.logging.SimulationAbort;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestRockets;

/**
 * The fin-stall tumble check exempts only the post-rail-exit kinematic AoA transient
 * (atan(wind / v) falling as thrust builds speed), not every step on which the AoA happens to fall.
 */
public class LaunchTransientTumbleTest extends BaseTestCase {

	private static final int[] SEEDS = { 0x51A7EA, 1, 42, 0xBEEF, 2026 };

	@Test
	public void transientRunsFromRodClearanceUntilTheAoaFirstStopsFalling() {
		Rocket rocket = TestRockets.makeEstesAlphaIII();
		FlightConfiguration config = rocket.getFlightConfigurationByIndex(0);
		SimulationStatus status = new SimulationStatus(config, new SimulationConditions());

		assertFalse(status.isInLaunchTransient(), "no transient before the rod is cleared");
		status.setLaunchRodCleared(true);
		assertTrue(status.isInLaunchTransient(), "transient starts at rod clearance");

		status.updateLaunchTransient(Double.NaN, 0.35);
		assertTrue(status.isInLaunchTransient(), "a NaN previous AoA (on the rod) does not end it");
		status.updateLaunchTransient(0.35, 0.30);
		status.updateLaunchTransient(0.30, 0.26);
		assertTrue(status.isInLaunchTransient(), "AoA falling every step: still the kinematic transient");

		status.updateLaunchTransient(0.26, 0.27);
		assertFalse(status.isInLaunchTransient(), "the first rising step ends the transient");

		// Later in flight a falling AoA (e.g. a tumbling body swinging back) must not reopen it.
		status.updateLaunchTransient(0.27, 0.20);
		assertFalse(status.isInLaunchTransient(), "the transient never reopens");

		SimulationStatus copy = new SimulationStatus(status);
		assertFalse(copy.isInLaunchTransient(), "a copy keeps the closed window");
	}

	@Test
	public void separatedStageGetsNoTransient() {
		Rocket rocket = TestRockets.makeEstesAlphaIII();
		SimulationStatus status = new SimulationStatus(rocket.getFlightConfigurationByIndex(0), new SimulationConditions());
		status.setLaunchRodCleared(true);
		SimulationStatus booster = new SimulationStatus(status);
		assertTrue(booster.isInLaunchTransient(), "a stepper copy carries the open window");
		booster.endLaunchTransient();
		assertFalse(booster.isInLaunchTransient());
		assertTrue(status.isInLaunchTransient(), "ending it on the copy leaves the original alone");
	}

	/**
	 * A finless Alpha III (CG well aft of CP) in a gusty crosswind must still be reported as
	 * tumbling: the launch-transient exemption must not hide a genuine divergence.
	 */
	@Test
	public void finlessRocketInCrosswindTumbles() throws Exception {
		for (int seed : SEEDS) {
			for (double wind : new double[] { 2.0, 5.0 }) {
				Rocket rocket = TestRockets.makeEstesAlphaIII();
				for (RocketComponent c : rocket) {
					if (c instanceof FinSet) {
						c.getParent().removeChild(c);
						break;
					}
				}
				Simulation sim = new Simulation(rocket);
				sim.setFlightConfigurationId(TestRockets.TEST_FCID_2);
				sim.getOptions().setISAAtmosphere(true);
				sim.getOptions().setTimeStep(0.01);
				sim.getOptions().setLaunchRodLength(0.3);
				sim.getOptions().getAverageWindModel().setAverage(wind);
				sim.getOptions().getAverageWindModel().setStandardDeviation(0.2 * wind);
				sim.getOptions().setRandomSeed(seed);
				sim.simulate();

				FlightDataBranch branch = sim.getSimulatedData().getBranch(0);
				boolean tumbled = branch.getFirstEvent(FlightEvent.Type.TUMBLE) != null;
				FlightEvent abort = branch.getFirstEvent(FlightEvent.Type.SIM_ABORT);
				boolean abortedTumbling = abort != null && abort.getData() instanceof SimulationAbort
						&& ((SimulationAbort) abort.getData()).getCause() == SimulationAbort.Cause.TUMBLE_UNDER_THRUST;
				assertTrue(tumbled || abortedTumbling,
						"finless rocket, wind " + wind + " m/s, seed " + seed + ": no tumble reported");
			}
		}
	}
}
