package info.openrocket.core.simulation;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.AbstractModule;
import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;
import com.google.inject.util.Modules;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.database.motor.MotorDatabase;
import info.openrocket.core.database.motor.ThrustCurveMotorSetDatabase;
import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.models.wind.MultiLevelPinkNoiseWindModel;
import info.openrocket.core.models.wind.PinkNoiseWindModel;
import info.openrocket.core.models.wind.WindModel;
import info.openrocket.core.models.wind.WindModelType;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.FlightConfigurationId;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.CoordinateIF;
import info.openrocket.core.util.TestParallel;
import info.openrocket.core.util.TestRepo;

/**
 * A simulation with identical inputs and seed must be bit-reproducible, run alone or alongside
 * other simulations.
 * <p>
 * Regression for the corpus nondeterminism where a different two or three Nike-Apache 1965
 * flights ended at t = 0 with zero apogee on every run, even within one JVM. Two defects
 * combined:
 * <ul>
 * <li>{@link SimulationOptions#setRandomSeed(int)} never reached the wind model, whose seed was
 * drawn from {@code new Random()} when the options were built, so every run flew a different
 * gust profile.</li>
 * <li>Off the 0.25 ft zero-length launcher, the crosswind gives an AoA of atan(wind / v) near
 * 18 deg at 6 m/s. The fin-stall check read that kinematic transient as a tumble and aborted
 * the flight ("tumble under thrust") whenever the gust happened to exceed about 2.0 m/s.</li>
 * </ul>
 */
public class SimulationDeterminismTest {

	private static final int SEED = 0x51A7EA;
	private static final int[] CROSSWIND_SEEDS = { SEED, 1, 7, 42, 0xBEEF, 2026 };
	private static final String ORK_DIR = "paper/data/ork/sounding_rockets/";

	/** The nine NASA X-721-67-103 flights and their launch angles from vertical (corpus values). */
	private static final String[] NIKE_APACHE_1965 = { "14_75_gr", "14_78_ua", "14_133_na", "14_210_gi",
			"14_213_ui", "14_214_ui", "14_242_ue", "14_244_ui", "14_247_ui" };
	private static final double[] NIKE_APACHE_1965_ANGLE_DEG = { 9.9, 5.0, 10.0, 6.0, 6.9, 6.0, 13.0, 10.0, 10.0 };

	@BeforeAll
	static void setup() {
		// The corpus .orks carry their thrust curves inline; an empty database is enough.
		Module applicationModule = new ServicesForTesting();
		Module dbOverrides = new AbstractModule() {
			@Override
			protected void configure() {
				bind(MotorDatabase.class).toInstance(new ThrustCurveMotorSetDatabase());
			}
		};
		Injector injector = Guice.createInjector(Modules.override(applicationModule).with(dbOverrides),
				new PluginModule());
		Application.setInjector(injector);
	}

	@Test
	void pinnedSeedFixesTheGustProfile() {
		WindModel a = turbulentOptions(SEED).toSimulationConditions().getWindModel();
		WindModel b = turbulentOptions(SEED).toSimulationConditions().getWindModel();
		WindModel other = turbulentOptions(SEED + 1).toSimulationConditions().getWindModel();
		boolean seedMatters = false;
		for (double t = 0; t < 20; t += 0.37) {
			CoordinateIF va = a.getWindVelocity(t, 100);
			assertEquals(va, b.getWindVelocity(t, 100), "gust at t=" + t);
			seedMatters |= !va.equals(other.getWindVelocity(t, 100));
		}
		assertTrue(seedMatters, "a different seed must give a different gust profile");
	}

	@Test
	void pinnedSeedFixesTheMultiLevelGustProfile() {
		SimulationOptions first = turbulentOptions(SEED);
		SimulationOptions second = turbulentOptions(SEED);
		for (SimulationOptions o : new SimulationOptions[] { first, second }) {
			o.setWindModelType(WindModelType.MULTI_LEVEL);
			MultiLevelPinkNoiseWindModel ml = o.getMultiLevelWindModel();
			ml.addWindLevel(1000, 6, 0.5, 1.0);
			ml.addWindLevel(3000, 9, 1.0, 1.5);
		}
		WindModel a = first.toSimulationConditions().getWindModel();
		WindModel b = second.toSimulationConditions().getWindModel();
		for (double t = 0; t < 20; t += 0.37) {
			double alt = 200 * t;
			assertEquals(a.getWindVelocity(t, alt, alt), b.getWindVelocity(t, alt, alt), "gust at t=" + t);
		}
	}

	@Test
	void multiLevelSeedFollowsTheLevelAltitudeNotItsListPosition() {
		SimulationOptions twoLevels = turbulentOptions(SEED);
		SimulationOptions threeLevels = turbulentOptions(SEED);
		twoLevels.setWindModelType(WindModelType.MULTI_LEVEL);
		threeLevels.setWindModelType(WindModelType.MULTI_LEVEL);
		twoLevels.getMultiLevelWindModel().addWindLevel(3000, 9, 1.0, 1.5);
		threeLevels.getMultiLevelWindModel().addWindLevel(3000, 9, 1.0, 1.5);
		// A level inserted below shifts the 3000 m level's list position from 1 to 2.
		threeLevels.getMultiLevelWindModel().addWindLevel(1000, 6, 0.5, 1.0);

		WindModel a = twoLevels.toSimulationConditions().getWindModel();
		WindModel b = threeLevels.toSimulationConditions().getWindModel();
		for (double t = 0; t < 20; t += 0.37) {
			// At and above the top level only that level's gusts apply.
			assertEquals(a.getWindVelocity(t, 4000, 4000), b.getWindVelocity(t, 4000, 4000), "gust at t=" + t);
		}
	}

	@Test
	void independentlyBuiltOptionsWithTheSameWindAreEqual() {
		// Each SimulationOptions draws its own wind-model seed at construction; that seed is not
		// a condition (the flown copy is re-seeded from the simulation seed).
		SimulationOptions source = turbulentOptions(SEED);
		SimulationOptions target = turbulentOptions(SEED + 1);
		target.getMultiLevelWindModel().loadFrom(source.getMultiLevelWindModel());
		assertEquals(source, target);

		int[] events = { 0 };
		target.addChangeListener(e -> events[0]++);
		target.copyConditionsFrom(source);
		assertEquals(0, events[0], "identical conditions must not be reported as a change");
		assertEquals(SEED + 1, target.getRandomSeed(), "the seed is copied only along with a real change");

		source.getAverageWindModel().setAverage(7);
		assertNotEquals(source, target);
		target.copyConditionsFrom(source);
		assertTrue(events[0] > 0, "a real wind change is reported");
	}

	@Test
	void cloneHasItsOwnTurbulenceGenerator() {
		PinkNoiseWindModel model = gusty(new PinkNoiseWindModel(SEED));
		PinkNoiseWindModel reference = gusty(new PinkNoiseWindModel(SEED));
		model.getWindVelocity(1.0, 0);
		reference.getWindVelocity(1.0, 0);

		PinkNoiseWindModel clone = model.clone();
		clone.getWindVelocity(30.0, 0);

		for (double t = 1.0; t < 5; t += 0.21) {
			assertEquals(reference.getWindVelocity(t, 0), model.getWindVelocity(t, 0),
					"advancing the clone changed the original's gusts at t=" + t);
		}

		boolean[] notified = { false };
		clone.addChangeListener(e -> notified[0] = true);
		model.fireChangeEvent();
		assertFalse(notified[0], "a listener on the clone must not hear the original");
	}

	@Test
	void clonedOptionsReportWindEditsToTheCopyOnly() {
		SimulationOptions original = turbulentOptions(SEED);
		SimulationOptions copy = original.clone();
		int[] originalEvents = { 0 };
		int[] copyEvents = { 0 };
		original.addChangeListener(e -> originalEvents[0]++);
		copy.addChangeListener(e -> copyEvents[0]++);

		copy.getAverageWindModel().setAverage(7);
		int afterAverage = copyEvents[0];
		assertTrue(afterAverage > 0, "average-wind edit on the copy");
		copy.getMultiLevelWindModel().getLevels().get(0).setSpeed(9);
		assertTrue(copyEvents[0] > afterAverage, "multi-level edit on the copy");
		assertEquals(0, originalEvents[0], "the original must not hear edits made to its copy");
	}

	@Test
	void nikeApacheFlightIsBitReproducibleSequentiallyAndInParallel() throws Exception {
		File ork = TestRepo.require(ORK_DIR + "nike_apache_1965_14_75_gr.ork");
		String reference = fingerprint(simulate(ork, 9.9, 25));
		// The two sequential reruns run one after the other on their own thread, alongside the
		// parallel batch below; both compare against the reference only.
		ExecutorService sequential = Executors.newSingleThreadExecutor();
		Future<List<String>> sequentialRuns = sequential.submit(() -> {
			List<String> fps = new ArrayList<>();
			for (int i = 0; i < 2; i++) {
				fps.add(fingerprint(simulate(ork, 9.9, 25)));
			}
			return fps;
		});
		sequential.shutdown();

		ExecutorService pool = Executors.newFixedThreadPool(6);
		try {
			List<Future<String>> runs = new ArrayList<>();
			for (int i = 0; i < 6; i++) {
				// Interleave a different vehicle so the shared aerodynamic caches see mixed keys.
				File interleaved = TestRepo.require(ORK_DIR + (i % 2 == 0 ? "nike_apache_1965_14_75_gr.ork"
						: "nike_cajun_hurricane.ork"));
				boolean same = interleaved.equals(ork);
				runs.add(pool.submit(() -> {
					String fp = fingerprint(simulate(interleaved, 9.9, 25));
					return same ? fp : null;
				}));
			}
			List<String> sequentialFps = sequentialRuns.get();
			for (int i = 0; i < sequentialFps.size(); i++) {
				assertSameFlight(reference, sequentialFps.get(i), "sequential rerun " + i);
			}
			for (Future<String> run : runs) {
				String fp = run.get();
				if (fp != null) {
					assertSameFlight(reference, fp, "parallel rerun");
				}
			}
		} finally {
			pool.shutdownNow();
		}
	}

	/**
	 * Several seeds, so the launcher-exit gust spans the range that used to trip the check
	 * (it fired whenever the gust exceeded about 2.0 m/s), not just one draw of it.
	 */
	@Test
	void crosswindOffZeroLengthLauncherIsNotATumble() throws Exception {
		// 54 independent flights: run them on all cores (TestParallel reports the first
		// failing flight in this loop order, as the sequential loop did).
		List<int[]> flights = new ArrayList<>();
		for (int seed : CROSSWIND_SEEDS) {
			for (int i = 0; i < NIKE_APACHE_1965.length; i++) {
				flights.add(new int[] { seed, i });
			}
		}
		TestParallel.map(flights, flight -> {
			int seed = flight[0];
			int i = flight[1];
			File ork = TestRepo.require(ORK_DIR + "nike_apache_1965_" + NIKE_APACHE_1965[i] + ".ork");
			String label = ork.getName() + " seed " + seed;
			FlightData data = simulate(ork, NIKE_APACHE_1965_ANGLE_DEG[i], 5, seed);
			FlightDataBranch sustainer = data.getBranch(0);
			assertNotNull(sustainer.getFirstEvent(FlightEvent.Type.LAUNCHROD), label);
			assertEquals(null, sustainer.getFirstEvent(FlightEvent.Type.SIM_ABORT), label + " aborted off the launcher");
			assertNotNull(sustainer.getFirstEvent(FlightEvent.Type.STAGE_SEPARATION), label + " did not reach Nike burnout");
			assertTrue(data.getMaxAltitude() > 1000, label + " max altitude " + data.getMaxAltitude());
			return null;
		});
	}

	/** Compare two fingerprints, naming only the first quantity that differs. */
	private static void assertSameFlight(String expected, String actual, String label) {
		String[] e = expected.split(";");
		String[] a = actual.split(";");
		for (int i = 0; i < Math.min(e.length, a.length); i++) {
			assertEquals(e[i], a[i], label + ": first difference");
		}
		assertEquals(e.length, a.length, label + ": number of recorded quantities and events");
	}

	private static SimulationOptions turbulentOptions(int seed) {
		SimulationOptions options = new SimulationOptions();
		options.setWindSpeedAverage(4);
		options.setWindTurbulenceIntensity(0.3);
		options.setRandomSeed(seed);
		return options;
	}

	private static PinkNoiseWindModel gusty(PinkNoiseWindModel model) {
		model.setAverage(5);
		model.setStandardDeviation(2);
		return model;
	}

	private static FlightData simulate(File ork, double launchAngleDeg, double maxTime) throws Exception {
		return simulate(ork, launchAngleDeg, maxTime, SEED);
	}

	private static FlightData simulate(File ork, double launchAngleDeg, double maxTime, int seed) throws Exception {
		OpenRocketDocument doc = new GeneralRocketLoader(ork).load();
		Rocket rocket = doc.getRocket();
		for (FlightConfigurationId fcid : rocket.getIds()) {
			if (fcid != null && rocket.getFlightConfiguration(fcid).hasMotors()) {
				rocket.setSelectedConfiguration(fcid);
				break;
			}
		}
		rocket.getSelectedConfiguration().setAllStages();
		Simulation sim = doc.getSimulations().isEmpty() ? new Simulation(doc, rocket) : doc.getSimulations().get(0);
		sim.setFlightConfigurationId(rocket.getSelectedConfiguration().getFlightConfigurationID());
		sim.getOptions().setTimeStep(0.05);
		sim.getOptions().setMaximumStepAngle(Math.toRadians(5));
		sim.getOptions().setMaxSimulationTime(maxTime);
		sim.getOptions().setRandomSeed(seed);
		sim.getOptions().setLaunchRodAngle(Math.toRadians(launchAngleDeg));
		sim.simulate();
		return sim.getSimulatedData();
	}

	/** Every recorded value and event, bit for bit, except the wall-clock computation time. */
	private static String fingerprint(FlightData data) {
		StringBuilder sb = new StringBuilder();
		for (int b = 0; b < data.getBranchCount(); b++) {
			FlightDataBranch branch = data.getBranch(b);
			sb.append(branch.getName()).append(':');
			for (FlightDataType type : branch.getTypes()) {
				if (type == FlightDataType.TYPE_COMPUTATION_TIME) {
					continue;
				}
				long hash = 1;
				for (Double v : branch.get(type)) {
					hash = 31 * hash + Double.doubleToLongBits(v == null ? Double.NaN : v);
				}
				sb.append(type.getName()).append('=').append(Long.toHexString(hash)).append(';');
			}
			for (FlightEvent e : branch.getEvents()) {
				sb.append(String.format(Locale.US, "%s@%a;", e.getType(), e.getTime()));
			}
		}
		assertNotEquals(0, sb.length());
		return sb.toString();
	}
}
