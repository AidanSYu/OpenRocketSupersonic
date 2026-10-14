package info.openrocket.core.simulation.perf;

import java.io.DataOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collection;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.stream.Stream;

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
import info.openrocket.core.file.motor.RASPMotorLoader;
import info.openrocket.core.file.rasaero.RASAeroMotorsLoader;
import info.openrocket.core.logging.Warning;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.preset.ComponentPreset;
import info.openrocket.core.preset.xml.OpenRocketComponentLoader;
import info.openrocket.core.rocketcomponent.FlightConfigurationId;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.simulation.FlightData;
import info.openrocket.core.simulation.FlightDataBranch;
import info.openrocket.core.simulation.FlightDataType;
import info.openrocket.core.simulation.FlightEvent;
import info.openrocket.core.simulation.SimulationStatus;
import info.openrocket.core.simulation.exception.SimulationException;
import info.openrocket.core.simulation.listeners.AbstractSimulationListener;
import info.openrocket.core.simulation.listeners.SimulationListener;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.CoordinateIF;
import info.openrocket.core.util.TestRepo;

/**
 * The flights used by the simulation performance harness and its golden-output parity gate:
 * every SimVReal corpus flight (the RASAero Sims CDX1 files plus MESOS 293K), the sounding-rocket
 * corpus (the flights of {@code SoundingRocketCorpusV2Test}, with its options and listeners) and
 * every simulation of every bundled example .ork.
 * <p>
 * A flight's {@link #fingerprint fingerprint} covers every recorded value of every branch bit for
 * bit (except the wall-clock computation time), every flight event and the warnings, so an
 * optimisation that changes any result in any way changes the fingerprint.
 */
public final class PerfCorpus {

	/** Seed used by the SimVReal and sounding corpus tests. */
	public static final int CORPUS_SEED = 0x51A7EA;
	/** Seed used by ExampleFilesTest. */
	public static final int EXAMPLE_SEED = 20260813;

	private static final String SIMVREAL_DIR = "simvreal/RasAero Sims";
	private static final String MESOS_DIR = "simvreal/Docs/Mesos";
	private static final String SOUNDING_DIR = "paper/data/ork/sounding_rockets";
	private static final String EXAMPLES_DIR = "core/src/main/resources/datafiles/examples";

	private static boolean initialized = false;

	private PerfCorpus() {
	}

	/** One flight: how to build its simulation and which extra listeners it flies with. */
	public static final class FlightCase {
		public final String id;
		final File file;
		final int simIndex;
		final Setup setup;
		final boolean ascentOnly;
		final double spinRevPerSec;
		final double launcherExitVelocityMps;

		FlightCase(String id, File file, int simIndex, Setup setup, boolean ascentOnly, double spinRevPerSec) {
			this(id, file, simIndex, setup, ascentOnly, spinRevPerSec, 0);
		}

		FlightCase(String id, File file, int simIndex, Setup setup, boolean ascentOnly, double spinRevPerSec,
				double launcherExitVelocityMps) {
			this.id = id;
			this.file = file;
			this.simIndex = simIndex;
			this.setup = setup;
			this.ascentOnly = ascentOnly;
			this.spinRevPerSec = spinRevPerSec;
			this.launcherExitVelocityMps = launcherExitVelocityMps;
		}

		/** Load the document and configure the simulation (not timed by the benchmarks). */
		public Prepared prepare() throws Exception {
			OpenRocketDocument doc = new GeneralRocketLoader(file).load();
			Simulation sim = setup.configure(doc, simIndex);
			List<SimulationListener> listeners = new ArrayList<>();
			if (setup instanceof SoundingSetup) {
				listeners.add(new LaunchSpinListener(spinRevPerSec * 2.0 * Math.PI));
				listeners.add(new ApogeeCutoffListener(ascentOnly));
				listeners.add(new LauncherExitVelocityListener(launcherExitVelocityMps));
			}
			return new Prepared(this, doc, sim, listeners.toArray(new SimulationListener[0]));
		}

		@Override
		public String toString() {
			return id;
		}
	}

	/** A loaded, configured simulation ready to fly. */
	public static final class Prepared {
		public final FlightCase flightCase;
		public final OpenRocketDocument document;
		public final Simulation simulation;
		final SimulationListener[] listeners;

		Prepared(FlightCase flightCase, OpenRocketDocument document, Simulation simulation,
				SimulationListener[] listeners) {
			this.flightCase = flightCase;
			this.document = document;
			this.simulation = simulation;
			this.listeners = listeners;
		}

		/**
		 * Fly the simulation.
		 *
		 * @return the exception that ended it (the sounding ascent-only cutoff ends that way), or null
		 */
		public Throwable fly() {
			try {
				simulation.simulate(listeners);
				return null;
			} catch (Throwable t) {
				return t;
			}
		}
	}

	interface Setup {
		Simulation configure(OpenRocketDocument doc, int simIndex);
	}

	/** SimVRealBenchmarkTest options. */
	private static final Setup SIMVREAL = (doc, i) -> {
		Simulation sim = doc.getSimulations().get(0);
		sim.getOptions().setTimeStep(0.05);
		sim.getOptions().setMaximumStepAngle(Math.toRadians(3));
		sim.getOptions().setMaxSimulationTime(2400);
		sim.getOptions().setRandomSeed(CORPUS_SEED);
		return sim;
	};

	/** SimVRealValidationTest options (MESOS). */
	private static final Setup MESOS = (doc, i) -> {
		Simulation sim = doc.getSimulations().get(0);
		sim.getOptions().setTimeStep(0.05);
		sim.getOptions().setRandomSeed(CORPUS_SEED);
		return sim;
	};

	/** ExampleFilesTest options: the stored options with a pinned seed. */
	private static final Setup EXAMPLE = (doc, i) -> {
		Simulation sim = doc.getSimulations().get(i);
		sim.getOptions().setRandomSeed(EXAMPLE_SEED);
		return sim;
	};

	/** SoundingRocketCorpusV2Test options. */
	static final class SoundingSetup implements Setup {
		final double angleDeg, altitudeM, maxTime, timeStep, maxStepAngleDeg;
		final double nozzleExitDiameterM;

		SoundingSetup(double angleDeg, double altitudeM, double maxTime, double timeStep, double maxStepAngleDeg) {
			this(angleDeg, altitudeM, maxTime, timeStep, maxStepAngleDeg, Double.NaN);
		}

		SoundingSetup(double angleDeg, double altitudeM, double maxTime, double timeStep, double maxStepAngleDeg,
				double nozzleExitDiameterM) {
			this.angleDeg = angleDeg;
			this.altitudeM = altitudeM;
			this.maxTime = maxTime;
			this.timeStep = timeStep;
			this.maxStepAngleDeg = maxStepAngleDeg;
			this.nozzleExitDiameterM = nozzleExitDiameterM;
		}

		@Override
		public Simulation configure(OpenRocketDocument doc, int simIndex) {
			Rocket rocket = doc.getRocket();
			for (FlightConfigurationId fcid : rocket.getIds()) {
				if (fcid != null && rocket.getFlightConfiguration(fcid).hasMotors()) {
					rocket.setSelectedConfiguration(fcid);
					break;
				}
			}
			rocket.getSelectedConfiguration().setAllStages();
			List<Simulation> sims = doc.getSimulations();
			Simulation sim;
			if (sims.isEmpty()) {
				sim = new Simulation(doc, rocket);
				doc.addSimulation(sim);
			} else {
				sim = sims.get(0);
			}
			sim.setFlightConfigurationId(rocket.getSelectedConfiguration().getFlightConfigurationID());
			sim.getOptions().setTimeStep(timeStep);
			sim.getOptions().setMaximumStepAngle(Math.toRadians(maxStepAngleDeg));
			sim.getOptions().setMaxSimulationTime(maxTime);
			sim.getOptions().setRandomSeed(CORPUS_SEED);
			sim.getOptions().setLaunchRodAngle(Math.toRadians(angleDeg));
			sim.getOptions().setLaunchAltitude(altitudeM);
			// as SoundingRocketCorpusV2Test: standard atmosphere from the launch site up
			sim.getOptions().setISAAtmosphere(true);
			if (!Double.isNaN(nozzleExitDiameterM)) {
				sim.getOptions().setNozzleExitDiameterForStage(0, nozzleExitDiameterM);
			}
			return sim;
		}
	}

	/**
	 * Bind the services the corpus needs: the bundled motor and component databases (for the
	 * examples) and the RASAero motor cache (for the CDX1 files). Idempotent.
	 */
	public static synchronized void init() throws IOException {
		if (initialized) {
			return;
		}
		Path core = TestRepo.root().resolve("core");
		// The preset loader builds components, which read the preferences: bind the basic services first
		Application.setInjector(Guice.createInjector(Modules.override(new ServicesForTesting()).with(new PluginModule())));
		ComponentPresetDatabase presets = loadPresets(core.resolve("src/main/resources/datafiles/components"));
		ThrustCurveMotorSetDatabase motors = loadMotors(core.resolve("src/main/resources/datafiles/thrustcurves/initial_motors.db"),
				core.resolve("build/tmp/perf-corpus"));
		Module overrides = new AbstractModule() {
			@Override
			protected void configure() {
				bind(ComponentPresetDao.class).toInstance(presets);
				bind(ThrustCurveMotorSetDatabase.class).toInstance(motors);
				bind(MotorDatabase.class).to(ThrustCurveMotorSetDatabase.class);
			}
		};
		Injector injector = Guice.createInjector(Modules.override(new ServicesForTesting()).with(overrides),
				new PluginModule());
		Application.setInjector(injector);

		RASAeroMotorsLoader.clearAllMotors();
		loadRasp(TestRepo.find("simvreal/rasp.eng"));
		loadRasp(TestRepo.find(MESOS_DIR + "/M787_Expanded_Nozzle_Sea_Level.eng"));
		loadRasp(TestRepo.find(MESOS_DIR + "/O4374_Sea_Level.eng"));
		initialized = true;
	}

	/** @return every flight of the corpus, in a fixed order */
	public static List<FlightCase> allCases() throws IOException {
		List<FlightCase> cases = new ArrayList<>();
		cases.addAll(simVRealCases());
		cases.addAll(soundingCases());
		cases.addAll(exampleCases());
		return cases;
	}

	public static List<FlightCase> simVRealCases() {
		List<FlightCase> cases = new ArrayList<>();
		File dir = TestRepo.find(SIMVREAL_DIR);
		if (dir != null) {
			File[] files = dir.listFiles((d, n) -> n.endsWith(".CDX1"));
			Arrays.sort(files, Comparator.comparing(File::getName));
			for (File f : files) {
				cases.add(new FlightCase("simvreal/" + f.getName(), f, 0, SIMVREAL, false, 0));
			}
		}
		File mesos = TestRepo.find(MESOS_DIR + "/MESOS 293K Flight.CDX1");
		if (mesos != null) {
			cases.add(new FlightCase("simvreal/MESOS 293K Flight.CDX1", mesos, 0, MESOS, false, 0));
		}
		return cases;
	}

	public static List<FlightCase> soundingCases() {
		List<FlightCase> cases = new ArrayList<>();
		File dir = TestRepo.find(SOUNDING_DIR);
		if (dir == null) {
			return cases;
		}
		// testV2SoundingRocketsAgainstSourceApogee: 900 s, 0.02 s, 3 deg, full flight.
		// {file, angle, altitude, spin, nozzle exit diameter, launcher exit velocity}
		double arcasNozzle = 0.045768;
		double arcasLauncher = 80 * 0.3048;
		Object[][] full = {
				{ "heros3.ork", 10.0, 391.0, 0.0, Double.NaN, 0.0 },
				{ "arcas_blunt_f2.ork", 5.0, 1219.2, 0.0, arcasNozzle, arcasLauncher },
				{ "arcas_blunt.ork", 5.0, 1219.2, 0.0, arcasNozzle, arcasLauncher },
				{ "arcas_secant.ork", 5.0, 1219.2, 0.0, arcasNozzle, arcasLauncher },
				{ "nike_apache.ork", 7.0, 0.0, 0.0, Double.NaN, 0.0 },
				{ "bbv.ork", 5.0, 30.0, 0.0, Double.NaN, 0.0 },
		};
		for (Object[] f : full) {
			cases.add(new FlightCase("sounding/" + f[0], new File(dir, (String) f[0]), 0,
					new SoundingSetup((Double) f[1], (Double) f[2], 900.0, 0.02, 3.0, (Double) f[4]), false,
					(Double) f[3], (Double) f[5]));
		}
		// testV2HistoricalSolids: ascent only, 320 s, 0.05 s, 5 deg
		Object[][] ascent = {
				{ "nike_apache_1965_14_75_gr.ork", 9.9, 0.0 },
				{ "nike_apache_1965_14_78_ua.ork", 5.0, 1219.2 },
				{ "nike_apache_1965_14_133_na.ork", 10.0, 0.0 },
				{ "nike_apache_1965_14_210_gi.ork", 6.0, 0.0 },
				{ "nike_apache_1965_14_213_ui.ork", 6.9, 0.0 },
				{ "nike_apache_1965_14_214_ui.ork", 6.0, 0.0 },
				{ "nike_apache_1965_14_242_ue.ork", 13.0, 0.0 },
				{ "nike_apache_1965_14_244_ui.ork", 10.0, 0.0 },
				{ "nike_apache_1965_14_247_ui.ork", 10.0, 0.0 },
				{ "nike_cajun_um.ork", 15.0, 0.0 },
				{ "nike_cajun_hurricane.ork", 15.0, 0.0 },
				{ "nike_deacon_flight1.ork", 15.0, 0.0 },
				{ "nike_deacon_flight2.ork", 15.0, 0.0 },
		};
		for (Object[] f : ascent) {
			cases.add(new FlightCase("sounding/" + f[0], new File(dir, (String) f[0]), 0,
					new SoundingSetup((Double) f[1], (Double) f[2], 320.0, 0.05, 5.0), true, 0.0));
		}
		return cases;
	}

	public static List<FlightCase> exampleCases() throws IOException {
		List<FlightCase> cases = new ArrayList<>();
		Path dir = TestRepo.root().resolve(EXAMPLES_DIR);
		List<Path> files;
		try (Stream<Path> s = Files.list(dir)) {
			files = s.filter(p -> p.getFileName().toString().endsWith(".ork"))
					.sorted(Comparator.comparing(p -> p.getFileName().toString())).toList();
		}
		for (Path p : files) {
			int n;
			try {
				n = new GeneralRocketLoader(p.toFile()).load().getSimulations().size();
			} catch (Exception e) {
				throw new IOException("cannot load " + p, e);
			}
			for (int i = 0; i < n; i++) {
				cases.add(new FlightCase("example/" + p.getFileName() + "#" + i, p.toFile(), i, EXAMPLE, false, 0));
			}
		}
		return cases;
	}

	/** @return the case with the given id */
	public static FlightCase find(String id) throws IOException {
		for (FlightCase c : allCases()) {
			if (c.id.equals(id)) {
				return c;
			}
		}
		throw new IllegalArgumentException("no corpus case " + id);
	}

	/**
	 * Every recorded value and event, bit for bit (except the wall-clock computation time), the
	 * warnings and the ending exception, as one line.
	 */
	public static String fingerprint(Prepared p, Throwable ended) {
		FlightData data = p.simulation.getSimulatedData();
		StringBuilder sb = new StringBuilder();
		sb.append(p.flightCase.id);
		if (data == null) {
			return sb.append("\tno-data\t").append(ended == null ? "-" : ended.getMessage()).toString();
		}
		long all = 1;
		long events = 1;
		int points = 0;
		for (FlightDataBranch branch : data.getBranches()) {
			all = 31 * all + branch.getName().hashCode();
			points += branch.getLength();
			for (FlightDataType type : sortedTypes(branch)) {
				all = 31 * all + type.getSymbol().hashCode();
				for (Double v : branch.get(type)) {
					all = 31 * all + Double.doubleToLongBits(v == null ? Double.NaN : v);
				}
			}
			for (FlightEvent e : branch.getEvents()) {
				events = 31 * events + e.getType().ordinal();
				events = 31 * events + Double.doubleToLongBits(e.getTime());
				events = 31 * events + (e.getSource() == null ? 0 : e.getSource().getName().hashCode());
			}
		}
		long warn = 1;
		WarningSet ws = p.simulation.getSimulatedWarnings();
		int warnCount = 0;
		if (ws != null) {
			List<String> w = new ArrayList<>();
			for (Warning x : ws) {
				w.add(x.toString());
			}
			w.sort(null);
			warnCount = w.size();
			for (String s : w) {
				warn = 31 * warn + s.hashCode();
			}
		}
		sb.append(String.format(Locale.US, "\tapogee=%s\tmaxV=%s\tmaxMach=%s\tflightTime=%s\tbranches=%d\tpoints=%d"
						+ "\tseries=%016x\tevents=%016x\twarnings=%d/%08x\tend=%s",
				hex(data.getMaxAltitude()), hex(data.getMaxVelocity()), hex(data.getMaxMachNumber()),
				hex(data.getFlightTime()), data.getBranchCount(), points, all, events, warnCount, (int) warn,
				ended == null ? "-" : ended.getClass().getSimpleName() + ":" + ended.getMessage()));
		return sb.toString();
	}

	private static String hex(double d) {
		return Double.toHexString(d) + "(" + String.format(Locale.US, "%.6g", d) + ")";
	}

	private static List<FlightDataType> sortedTypes(FlightDataBranch branch) {
		List<FlightDataType> types = new ArrayList<>();
		for (FlightDataType t : branch.getTypes()) {
			if (t != FlightDataType.TYPE_COMPUTATION_TIME) {
				types.add(t);
			}
		}
		types.sort(Comparator.comparing(FlightDataType::getSymbol).thenComparing(FlightDataType::getName));
		return types;
	}

	/**
	 * Write every recorded series of the flight (for the tolerance comparison of
	 * {@link SimulationPerfMain}): per branch its name, then per type its symbol and values.
	 */
	public static void dump(Prepared p, DataOutputStream out) throws IOException {
		FlightData data = p.simulation.getSimulatedData();
		if (data == null) {
			out.writeInt(0);
			return;
		}
		out.writeInt(data.getBranchCount());
		for (FlightDataBranch branch : data.getBranches()) {
			out.writeUTF(branch.getName());
			List<FlightDataType> types = sortedTypes(branch);
			out.writeInt(types.size());
			for (FlightDataType type : types) {
				out.writeUTF(type.getSymbol() + "|" + type.getName());
				List<Double> values = branch.get(type);
				out.writeInt(values.size());
				for (Double v : values) {
					out.writeDouble(v == null ? Double.NaN : v);
				}
			}
		}
	}

	private static ComponentPresetDatabase loadPresets(Path dir) throws IOException {
		ComponentPresetDatabase dao = new ComponentPresetDatabase();
		OpenRocketComponentLoader loader = new OpenRocketComponentLoader();
		try (Stream<Path> files = Files.walk(dir)) {
			for (Path file : files.filter(p -> p.getFileName().toString().toLowerCase().endsWith(".orc")).sorted()
					.toList()) {
				try (InputStream is = Files.newInputStream(file)) {
					Collection<ComponentPreset> presets = loader.load(is, file.getFileName().toString());
					dao.addAll(presets);
				}
			}
		}
		return dao;
	}

	private static ThrustCurveMotorSetDatabase loadMotors(Path db, Path tmp) throws IOException {
		Files.createDirectories(tmp);
		Path copy = tmp.resolve("initial_motors-" + ProcessHandle.current().pid() + ".db");
		Files.copy(db, copy, java.nio.file.StandardCopyOption.REPLACE_EXISTING);
		ThrustCurveMotorSetDatabase set = new ThrustCurveMotorSetDatabase();
		try {
			for (ThrustCurveMotor m : ThrustCurveMotorSQLiteDatabase.readDatabase(copy.toFile())) {
				set.addMotor(m);
			}
		} catch (Exception e) {
			throw new IOException("cannot read motor database " + copy, e);
		} finally {
			Files.deleteIfExists(copy);
		}
		return set;
	}

	private static void loadRasp(File file) throws IOException {
		if (file == null) {
			return;
		}
		try (InputStream stream = new FileInputStream(file)) {
			for (ThrustCurveMotor.Builder b : new RASPMotorLoader().load(stream, "rasp.eng")) {
				try {
					RASAeroMotorsLoader.addMotorToCache(b.build());
				} catch (Exception e) {
					// skipped, as the corpus tests do
				}
			}
		}
	}

	/** SoundingRocketCorpusV2Test.ApogeeCutoffListener: abort 0.5 s after apogee. */
	static final class ApogeeCutoffListener extends AbstractSimulationListener {
		static final String MARKER = "ASCENT-ONLY-CUTOFF";
		private final boolean enabled;
		private boolean apogeeReached = false;
		private double apogeeTime = Double.NaN;

		ApogeeCutoffListener(boolean enabled) {
			this.enabled = enabled;
		}

		@Override
		public boolean handleFlightEvent(SimulationStatus status, FlightEvent event) {
			if (enabled && !apogeeReached && event.getType() == FlightEvent.Type.APOGEE) {
				apogeeReached = true;
				apogeeTime = status.getSimulationTime();
			}
			return true;
		}

		@Override
		public void postStep(SimulationStatus status) throws SimulationException {
			if (enabled && apogeeReached && status.getSimulationTime() > apogeeTime + 0.5) {
				throw new SimulationException(MARKER);
			}
		}
	}

	/** SoundingRocketCorpusV2Test.LauncherExitVelocityListener: start at the launcher's exit velocity. */
	static final class LauncherExitVelocityListener extends AbstractSimulationListener {
		private final double velocityMps;

		LauncherExitVelocityListener(double velocityMps) {
			this.velocityMps = velocityMps;
		}

		@Override
		public void startSimulation(SimulationStatus status) {
			if (velocityMps > 0) {
				status.setRocketVelocity(status.getRocketOrientationQuaternion()
						.rotate(new Coordinate(0, 0, velocityMps)));
			}
		}
	}

	/** SoundingRocketCorpusV2Test.LaunchSpinListener: add body-axis spin at launch-rod clearance. */
	static final class LaunchSpinListener extends AbstractSimulationListener {
		private final double spin;
		private boolean injected = false;

		LaunchSpinListener(double spinRadPerSec) {
			this.spin = spinRadPerSec;
		}

		@Override
		public boolean handleFlightEvent(SimulationStatus status, FlightEvent event) {
			if (!injected && event.getType() == FlightEvent.Type.LAUNCHROD) {
				CoordinateIF z = status.getRocketOrientationQuaternion().rotateZ();
				CoordinateIF current = status.getRocketRotationVelocity();
				status.setRocketRotationVelocity(new Coordinate(current.getX() + z.getX() * spin,
						current.getY() + z.getY() * spin, current.getZ() + z.getZ() * spin));
				injected = true;
			}
			return true;
		}
	}
}
