package info.openrocket.core.file.openrocket;

import com.google.inject.AbstractModule;
import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;
import com.google.inject.util.Modules;
import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.database.ComponentPresetDao;
import info.openrocket.core.database.ComponentPresetDatabase;
import info.openrocket.core.database.motor.MotorDatabase;
import info.openrocket.core.database.motor.ThrustCurveMotorSQLiteDatabase;
import info.openrocket.core.database.motor.ThrustCurveMotorSetDatabase;
import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.file.RocketLoadException;
import info.openrocket.core.logging.MessagePriority;
import info.openrocket.core.logging.Warning;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.preset.ComponentPreset;
import info.openrocket.core.preset.xml.OpenRocketComponentLoader;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.TestParallel;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;

import java.io.IOException;
import java.io.InputStream;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.Collection;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.Future;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.fail;

public class ExampleFilesTest extends BaseTestCase {

	/** Fixed wind-model seed so example simulations are reproducible run to run. */
	private static final int EXAMPLE_SIMULATION_SEED = 20260813;

	private static volatile boolean initialized = false;
	private static Path coreModuleRoot;
	private static Injector previousInjector;

	private static final Map<String, ExpectedWarnings> EXPECTATIONS = new HashMap<>();

	static {
		EXPECTATIONS.put("A simple model rocket.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Simulation 1", 0, 0, 0)
				.simulationWarnings("Simulation 2", 0, 0, 0)
				.simulationWarnings("Simulation 3 - too short delay", 0, 1, 0)
				.simulationWarnings("Simulation 4", 0, 0, 0)
				.simulationWarnings("Simulation 5", 0, 0, 0)
				.build());

		EXPECTATIONS.put("Two stage high power rocket.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Simulation 1", 1, 0, 0)
				.simulationWarnings("Simulation 2", 1, 0, 0)
				.build());

		// Simulation 1: informative=1 is Warning.HIGH_AOA ("body lift and CP are less
		// accurate above 15 deg AoA"), an advisory this fork adds that upstream has no
		// equivalent of. It fires during the genuine high-AoA coast between stages, and is
		// already inhibited while tumbling, under recovery, or landed. In Simulations 2 and 3
		// that coast passes 20 deg, so normal=1 is Warning.HIGH_AOA_VORTEX; with the pitch damping
		// taken about the CG rather than the nose tip the rocket is no longer over-damped there.
		// Simulation 1 sits at the 20 deg threshold: it passed it with fin friction at the fin chord
		// Reynolds number (2026-10) and stays just below it since the corpus-sized base-drag and
		// laminar-run constants are off (2026-11), so it has no HIGH_AOA_VORTEX.
		EXPECTATIONS.put("Three stage low power rocket.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Simulation 1", 1, 0, 0)
				.simulationWarnings("Simulation 2", 1, 1, 0)
				.simulationWarnings("Simulation 3", 1, 1, 0)
				.build());

		EXPECTATIONS.put("ARC payload rocket.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Simulation 1", 0, 0, 0)
				.build());

		EXPECTATIONS.put("Tube fin rocket.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Simulation 1", 0, 0, 0)
				.build());

		// ----------------------------

		EXPECTATIONS.put("Deployable payload.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Simulation 1", 0, 0, 0)
				.simulationWarnings("Simulation 2", 0, 0, 0)
				.simulationWarnings("Simulation 3 - too short delay", 0, 2, 0)
				.simulationWarnings("Simulation 4", 0, 0, 0)
				.simulationWarnings("Simulation 5", 0, 0, 0)
				.build());

		EXPECTATIONS.put("Airstart timing.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Simulation 1", 0, 1, 0)
				.simulationWarnings("Simulation 2", 0, 1, 0)
				.simulationWarnings("Simulation 3", 0, 1, 0)
				.simulationWarnings("Simulation 4", 0, 1, 0)
				.simulationWarnings("Simulation 5", 0, 1, 0)
				.build());

		EXPECTATIONS.put("Base drag hack (short-wide).ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Simulation 1", 1, 0, 0)
				.simulationWarnings("Simulation 2", 1, 0, 0)
				.simulationWarnings("Simulation 3", 1, 0, 0)
				.build());

		// Simulation 3 no longer logs the "recovery device deployment at high speed" warning,
		// which matches current unstable (48f40ba99). The fork had logged it, as the upstream
		// merge-base 1a6bdda98 does, while its pitch damping took the moment arms from the nose
		// tip instead of the CG; with the CG arms the device deploys below the warning speed.
		// Since the 2026-10 drag audit it logs it again (deployment at 20.5 m/s against the 20 m/s
		// threshold): the rail buttons now feel the boundary-layer dynamic pressure of a 1/7-power
		// profile instead of upstream's linear one, which lowers this model's apogee by 1.3% and
		// moves the deployment point.
		EXPECTATIONS.put("Chute release.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Simulation 2", 0, 0, 0)
				.simulationWarnings("Simulation 3", 0, 1, 0)
				.build());

		// Simulation 3: one of the two "deployment at high speed" warnings no longer fires,
		// for the same reason as Chute release.ork above -- the revised drag model lowers
		// the speed at which the second device deploys.
		EXPECTATIONS.put("Dual parachute deployment.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Simulation 1", 0, 1, 0)
				.simulationWarnings("Simulation 2", 0, 1, 0)
				.simulationWarnings("Simulation 3", 0, 1, 0)
				.simulationWarnings("Simulation 4", 0, 1, 0)
				.simulationWarnings("Simulation 5", 0, 1, 0)
				.simulationWarnings("Simulation 6", 0, 1, 0)
				.build());

		EXPECTATIONS.put("Clustered motors.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Simulation 1", 0, 0, 0)
				.simulationWarnings("Simulation 2", 0, 0, 0)
				.simulationWarnings("Simulation 3 - too short delay", 0, 1, 0)
				.simulationWarnings("Simulation 4", 0, 0, 0)
				.simulationWarnings("Simulation 5", 0, 0, 0)
				.build());

		// Simulation 1 reaches about 26 deg AoA during the booster-separation transient, so
		// both of this fork's high-AoA advisories fire: informative=1 is Warning.HIGH_AOA
		// and normal=1 is Warning.HIGH_AOA_VORTEX. Neither exists upstream. This case also
		// used to raise a HIGH-priority FORCE_COEFFICIENT_CLAMPED warning, because the flat
		// Cd ceiling of 10 clipped the (physical) crossflow drag of a slender body at that
		// AoA; the ceiling now scales with sin^2(AoA), so no clamp occurs.
		EXPECTATIONS.put("Parallel booster staging.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Simulation 1", 1, 1, 0)
				.simulationWarnings("Simulation 2", 0, 0, 0)
				.build());

		EXPECTATIONS.put("Pods--airframes and winglets.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Simulation 1", 0, 0, 0)
				.simulationWarnings("Simulation 2", 0, 0, 0)
				.simulationWarnings("Simulation 3", 0, 0, 0)
				.simulationWarnings("Simulation 4", 0, 0, 0)
				.simulationWarnings("Simulation 5", 0, 0, 0)
				.build());

		// Powered Pods with Recovery Devices: the pods separate during their motors' tail-off and
		// are statically unstable on their own (CG 0.761 m aft of CP 0.732 m), so a separated pod
		// diverges, passes 15 deg AoA (informative=1 is Warning.HIGH_AOA) and tumbles while its
		// motor still has thrust (critical=1 is Warning.TUMBLE_UNDER_THRUST). A separated stage
		// tumbling under thrust no longer aborts the simulation; only the rocket itself does.
		// The quadratic damping heuristic about the nose tip had held the pod's attitude. The
		// unpowered pods pass 15 deg the same way before they tumble (informative=1). With fin
		// friction at the fin chord Reynolds number (2026-10) the powered pods pass 20 deg before
		// the tumble (normal=1, Warning.HIGH_AOA_VORTEX). With the fins' blunt trailing edges charged as
		// two-dimensional bases (2026-10) they tumble before passing 20 deg again (normal=0).
		EXPECTATIONS.put("Pods--powered with recovery deployment.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("BoosterOnly [Turn off Sustainer]", 0, 0, 0)
				.simulationWarnings("Powered Pods with Recovery Devices", 1, 0, 1)
				.simulationWarnings("Sustainer Only [Turn Off Booster]", 0, 0, 0)
				.simulationWarnings("Unpowered Pods", 1, 0, 0)
				.build());

		// ----------------------------

		EXPECTATIONS.put("Simulation extensions.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Active roll control", 0, 0, 0)
				.simulationWarnings("No controlling", 0, 0, 0)
				.simulationWarnings("Roll control + air-start", 1, 0, 0)
				.build());

		EXPECTATIONS.put("Simulation scripting.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Active roll control", 0, 0, 0)
				.simulationWarnings("No controlling", 0, 0, 0)
				.simulationWarnings("Roll control + air-start", 0, 0, 0)
				.build());

		// ----------------------------

		EXPECTATIONS.put("3D printable nose cone and fins.ork", ExpectedWarnings.builder()
				.openWarnings(0, 0, 0)
				.simulationWarnings("Simulation 1", 0, 0, 0)
				.simulationWarnings("Simulation 2", 0, 0, 0)
				.simulationWarnings("Simulation 3 - too short delay", 0, 1, 0)
				.simulationWarnings("Simulation 4", 0, 0, 0)
				.simulationWarnings("Simulation 5", 0, 0, 0)
				.build());

	}

	@BeforeAll
	public static void setUp() throws Exception {
		if (initialized) {
			return;
		}

		if (Application.getInjector() == null) {
			BaseTestCase.setUp();
		}
		previousInjector = Application.getInjector();

		coreModuleRoot = findCoreModuleRoot();

		ComponentPresetDatabase componentPresetDatabase = loadComponentPresetDatabase(coreModuleRoot);
		ThrustCurveMotorSetDatabase motorDatabase = loadMotorDatabase(coreModuleRoot);

		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		Module dbOverrides = new AbstractModule() {
			@Override
			protected void configure() {
				bind(ComponentPresetDao.class).toInstance(componentPresetDatabase);
				bind(ThrustCurveMotorSetDatabase.class).toInstance(motorDatabase);
				bind(MotorDatabase.class).to(ThrustCurveMotorSetDatabase.class);
			}
		};
		Injector injector = Guice.createInjector(Modules.override(applicationModule).with(dbOverrides), pluginModule);

		Application.setInjector(injector);
		initialized = true;

		// Open and fly every example on the TestParallel pool now; each parameterized
		// invocation below then only checks its file's (deterministic, seeded) results.
		RUNS.clear();
		for (Path orkFile : exampleOrkFiles().toList()) {
			RUNS.put(orkFile.getFileName().toString(), TestParallel.submit(() -> openAndSimulate(orkFile)));
		}
	}

	@AfterAll
	public static void tearDown() {
		TestParallel.awaitQuietly(RUNS.values());
		if (previousInjector != null) {
			Application.setInjector(previousInjector);
		}
	}

	/** An opened example document after flying all of its simulations. */
	private static final class ExampleRun {
		final WarningSet openWarnings;
		final OpenRocketDocument doc;
		/** The exception each failed simulation threw. */
		final Map<Simulation, Exception> failures = new HashMap<>();

		ExampleRun(WarningSet openWarnings, OpenRocketDocument doc) {
			this.openWarnings = openWarnings;
			this.doc = doc;
		}
	}

	private static final Map<String, Future<TestLog.Captured<ExampleRun>>> RUNS = new ConcurrentHashMap<>();

	private static ExampleRun openAndSimulate(Path orkFile) throws RocketLoadException {
		GeneralRocketLoader loader = new GeneralRocketLoader(orkFile.toFile());
		ExampleRun run = new ExampleRun(loader.getWarnings(), loader.load());
		for (Simulation simulation : run.doc.getSimulations()) {
			// SimulationOptions seeds itself with `new Random().nextInt()`, which drives the
			// PinkNoiseWindModel. Without pinning it, every run flies a different gust
			// profile, so warnings that sit near a threshold (high AoA, coefficient clamp)
			// appear and disappear between runs and this test flickers. Pin the seed so the
			// expectations below describe one reproducible flight.
			simulation.getOptions().setRandomSeed(EXAMPLE_SIMULATION_SEED);
			try {
				simulation.simulate();
			} catch (Exception e) {
				run.failures.put(simulation, e);
			}
		}
		return run;
	}

	static Stream<Path> exampleOrkFiles() {
		Path root = coreModuleRoot != null ? coreModuleRoot : findCoreModuleRoot();
		Path examplesDir = root.resolve("src/main/resources/datafiles/examples");
		try (Stream<Path> stream = Files.list(examplesDir)) {
			return stream
					.filter(p -> p.getFileName().toString().toLowerCase().endsWith(".ork"))
					.sorted(Comparator.comparing(p -> p.getFileName().toString()))
					.toList()
					.stream();
		} catch (IOException e) {
			throw new UncheckedIOException(e);
		}
	}

	@ParameterizedTest(name = "{0}")
	@MethodSource("exampleOrkFiles")
	public void openAndSimulateExampleFileHasNoWarnings(Path orkFile) throws Exception {
		String fileName = orkFile.getFileName().toString();
		ExpectedWarnings expected = EXPECTATIONS.get(fileName);

		Future<TestLog.Captured<ExampleRun>> prefetched = RUNS.remove(fileName);
		ExampleRun run = prefetched != null ? TestParallel.get(prefetched) : openAndSimulate(orkFile);
		OpenRocketDocument doc = run.doc;

		WarningCounts openWarnings = countRelevantWarnings(run.openWarnings);
		if (expected != null) {
			assertEquals(expected.openWarnings, openWarnings, () -> "Warnings when opening " + orkFile + " (expected=" + expected.openWarnings +
					", actual=" + openWarnings + "):\n" + formatWarnings(run.openWarnings));
		}

		Map<String, WarningCounts> actualSimWarnings = new HashMap<>();
		for (Simulation simulation : doc.getSimulations()) {
			Exception e = run.failures.get(simulation);
			if (e != null) {
				fail("Simulation failed for " + orkFile + " (" + simulation.getName() + "): " + e.getMessage(), e);
			}

			WarningSet warnings = simulation.getSimulatedWarnings();
			WarningCounts simulationWarnings = warnings == null ? WarningCounts.MISSING : countRelevantWarnings(warnings);
			actualSimWarnings.put(simulation.getName(), simulationWarnings);

			if (expected != null) {
				WarningCounts expectedSimWarnings = expected.simulationWarnings.get(simulation.getName());
				if (expectedSimWarnings == null) {
					fail("Missing expected warnings configuration for " + fileName + " simulation '" +
							simulation.getName() + "'.\n\n" + expectationSnippet(fileName, openWarnings, actualSimWarnings));
				}

				assertEquals(expectedSimWarnings, simulationWarnings, () -> "Warnings when simulating " + orkFile + " (" + simulation.getName() + ") " +
						"(expected=" + expectedSimWarnings + ", actual=" + simulationWarnings + "):\n" +
						(warnings == null ? "<null WarningSet>" : formatWarnings(warnings)));
			}

			// Every bundled example simulation must complete
			assertFalse(simulation.hasErrors(),
					() -> "Simulation aborted for " + orkFile + " (" + simulation.getName() + ")");
		}

		if (expected == null) {
			fail("Missing expected warnings configuration for example file: " + fileName +
					".\n\n" + expectationSnippet(fileName, openWarnings, actualSimWarnings));
		}
	}

	private static WarningCounts countRelevantWarnings(WarningSet warnings) {
		int informative = 0;
		int normal = 0;
		int critical = 0;

		for (Warning w : warnings) {
			MessagePriority priority = w.getPriority();
			if (priority == null) {
				normal++;
				continue;
			}

			switch (priority) {
				case LOW -> informative++;
				case NORMAL -> normal++;
				case HIGH -> critical++;
			}
		}
		return new WarningCounts(informative, normal, critical);
	}

	private static String formatWarnings(WarningSet warnings) {
		StringBuilder sb = new StringBuilder();
		for (Warning w : warnings) {
			sb.append("- ").append(w.getPriority()).append(": ").append(w).append("\n");
		}
		return sb.toString();
	}

	private static ComponentPresetDatabase loadComponentPresetDatabase(Path coreRoot) throws IOException {
		Path presetsDir = coreRoot.resolve("src/main/resources/datafiles/components");
		if (!Files.isDirectory(presetsDir)) {
			throw new IOException("Component preset directory not found: " + presetsDir);
		}

		ComponentPresetDatabase dao = new ComponentPresetDatabase();
		OpenRocketComponentLoader loader = new OpenRocketComponentLoader();

		try (Stream<Path> files = Files.walk(presetsDir)) {
			List<Path> presetFiles = files
					.filter(p -> p.getFileName().toString().toLowerCase().endsWith(".orc"))
					.sorted()
					.toList();

			for (Path file : presetFiles) {
				try (InputStream is = Files.newInputStream(file)) {
					Collection<ComponentPreset> presets = loader.load(is, file.getFileName().toString());
					dao.addAll(presets);
				}
			}
		}

		return dao;
	}

	private static ThrustCurveMotorSetDatabase loadMotorDatabase(Path coreRoot) throws IOException {
		Path bundledDb = coreRoot.resolve("src/main/resources/datafiles/thrustcurves/initial_motors.db");
		if (!Files.isRegularFile(bundledDb)) {
			throw new IOException("Bundled motor database not found: " + bundledDb);
		}

		Path tmpDir = coreRoot.resolve("build/tmp/example-ork-tests");
		Files.createDirectories(tmpDir);
		Path dbCopy = tmpDir.resolve("initial_motors.db");
		Files.copy(bundledDb, dbCopy, StandardCopyOption.REPLACE_EXISTING);

		List<ThrustCurveMotor> motors;
		try {
			motors = ThrustCurveMotorSQLiteDatabase.readDatabase(dbCopy.toFile());
		} catch (Exception e) {
			throw new IOException("Failed to read motor database: " + dbCopy, e);
		}

		ThrustCurveMotorSetDatabase db = new ThrustCurveMotorSetDatabase();
		for (ThrustCurveMotor motor : motors) {
			db.addMotor(motor);
		}
		return db;
	}

	private static Path findCoreModuleRoot() {
		Path cwd = Path.of("").toAbsolutePath().normalize();

		if (Files.isDirectory(cwd.resolve("src/main/resources/datafiles/examples"))) {
			return cwd;
		}
		if (Files.isDirectory(cwd.resolve("core/src/main/resources/datafiles/examples"))) {
			return cwd.resolve("core");
		}
		throw new IllegalStateException("Unable to locate core module root from working directory: " + cwd);
	}

	private static String expectationSnippet(String fileName, WarningCounts openWarnings, Map<String, WarningCounts> simWarnings) {
		StringBuilder sb = new StringBuilder();
		sb.append("EXPECTATIONS.put(\"").append(fileName).append("\", ExpectedWarnings.builder()\n");
		sb.append("\t\t.openWarnings(").append(openWarnings.informative).append(", ").append(openWarnings.normal)
				.append(", ").append(openWarnings.critical).append(")\n");
		simWarnings.entrySet().stream()
				.sorted(Map.Entry.comparingByKey())
				.forEach(e -> sb.append("\t\t.simulationWarnings(\"").append(e.getKey()).append("\", ")
						.append(e.getValue().informative).append(", ").append(e.getValue().normal).append(", ")
						.append(e.getValue().critical).append(")\n"));
		sb.append("\t\t.build());\n");
		return sb.toString();
	}

	private static final class WarningCounts {
		private static final WarningCounts MISSING = new WarningCounts(-1, -1, -1);

		private final int informative;
		private final int normal;
		private final int critical;

		private WarningCounts(int informative, int normal, int critical) {
			this.informative = informative;
			this.normal = normal;
			this.critical = critical;
		}

		@Override
		public boolean equals(Object obj) {
			if (this == obj) {
				return true;
			}
			if (!(obj instanceof WarningCounts other)) {
				return false;
			}
			return this.informative == other.informative &&
					this.normal == other.normal &&
					this.critical == other.critical;
		}

		@Override
		public int hashCode() {
			int result = Integer.hashCode(informative);
			result = 31 * result + Integer.hashCode(normal);
			result = 31 * result + Integer.hashCode(critical);
			return result;
		}

		@Override
		public String toString() {
			return "{informative=" + informative + ", normal=" + normal + ", critical=" + critical + "}";
		}
	}

	private static final class ExpectedWarnings {
		private final WarningCounts openWarnings;
		private final Map<String, WarningCounts> simulationWarnings;

		private ExpectedWarnings(WarningCounts openWarnings, Map<String, WarningCounts> simulationWarnings) {
			this.openWarnings = openWarnings;
			this.simulationWarnings = simulationWarnings;
		}

		private static Builder builder() {
			return new Builder();
		}

		private static final class Builder {
			private WarningCounts openWarnings;
			private final Map<String, WarningCounts> simulationWarnings = new HashMap<>();

			private Builder openWarnings(int informative, int normal, int critical) {
				this.openWarnings = new WarningCounts(informative, normal, critical);
				return this;
			}

			private Builder simulationWarnings(String simulationName, int informative, int normal, int critical) {
				this.simulationWarnings.put(simulationName, new WarningCounts(informative, normal, critical));
				return this;
			}

			private ExpectedWarnings build() {
				return new ExpectedWarnings(openWarnings, Map.copyOf(simulationWarnings));
			}
		}
	}
}
