package info.openrocket.core.compare;

import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.io.PrintWriter;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Enumeration;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.Callable;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;

import javax.xml.XMLConstants;
import javax.xml.parsers.DocumentBuilderFactory;

import org.junit.jupiter.api.Test;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.NodeList;

import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.file.motor.GeneralMotorLoader;
import info.openrocket.core.file.rasaero.RASAeroCommonConstants;
import info.openrocket.core.file.rasaero.RASAeroMotorsLoader;
import info.openrocket.core.logging.SimulationAbort;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.masscalc.MassCalculator;
import info.openrocket.core.models.atmosphere.ExtendedISAModel;
import info.openrocket.core.motor.Motor;
import info.openrocket.core.motor.MotorConfiguration;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.FlightConfigurationId;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.simulation.FlightData;
import info.openrocket.core.simulation.FlightDataBranch;
import info.openrocket.core.simulation.FlightEvent;
import info.openrocket.core.simulation.SimulationOptions;
import info.openrocket.core.simulation.SimulationStatus;
import info.openrocket.core.simulation.exception.SimulationException;
import info.openrocket.core.simulation.listeners.AbstractSimulationListener;
import info.openrocket.core.simulation.listeners.SimulationListener;
import info.openrocket.core.util.Coordinate;

/**
 * Flies OpenRocket Plus's apogee benchmarks in whichever program this harness is compiled into,
 * with the settings of OpenRocket Plus's own tests, and writes one CSV row per flight.
 *
 * <p>Modes ({@code -PcompareModes=bench,defaults}):
 * <ul>
 * <li>{@code bench}: the program's own unit-test preferences (as OpenRocket Plus's benchmark
 * tests run) and, for RASAero files, the launch-site atmosphere OpenRocket Plus's importer
 * derives from the file (station pressure = the file's sea-level pressure times the standard-day
 * ratio p_ISA(h)/p0, the file's temperature), set through the public SimulationOptions API
 * after import. In OpenRocket Plus this repeats what its importer already did.</li>
 * <li>{@code defaults}: the preferences of a fresh installation and nothing set by the harness
 * beyond the benchmark's step, step angle, maximum time and seed: the program's own handling of
 * the file (stock OpenRocket 24.12 keeps its default standard atmosphere from the launch
 * altitude and ignores the file's temperature and pressure).</li>
 * </ul>
 * Scoring is identical for both programs: a barometric record is compared with the reading of a
 * standard-atmosphere altimeter zeroed on the pad (OpenRocket Plus's
 * SimVRealBenchmarkTest.baroIndicatedApogee, a pure function of the atmosphere the simulation
 * flew and the apogee), every other record with the geometric apogee.
 */
public class CompareFlightsTest {

	static final long SEED = 0x51A7EA;
	static final double M_TO_FT = 3.28084;

	enum Mode {
		BENCH, DEFAULTS
	}

	static List<Mode> modes() {
		List<Mode> m = new ArrayList<>();
		for (String s : CompareEnv.setting("modes", "bench,defaults").split(",")) {
			m.add(Mode.valueOf(s.trim().toUpperCase(Locale.ROOT)));
		}
		return m;
	}

	// ---------------------------------------------------------------------------------- motors

	/** rasp.eng then the two MESOS motors, in that order (as RASAeroPublishedComparisonTest loads them). */
	static List<ThrustCurveMotor> rasaeroMotors() {
		List<ThrustCurveMotor> m = new ArrayList<>(CompareEnv.loadMotors(CompareEnv.data("simvreal/rasp.eng")));
		m.addAll(CompareEnv.loadMotors(CompareEnv.data("simvreal/Docs/Mesos/M787_Expanded_Nozzle_Sea_Level.eng")));
		m.addAll(CompareEnv.loadMotors(CompareEnv.data("simvreal/Docs/Mesos/O4374_Sea_Level.eng")));
		return m;
	}

	/**
	 * The thrust curves embedded in the sounding-rocket .ork files (thrustcurves/&lt;digest&gt;.rse
	 * entries), each given its entry name as digest so a program that looks .ork motors up in its
	 * motor database by digest finds exactly the embedded curve.
	 */
	static List<ThrustCurveMotor> embeddedMotors() throws IOException {
		Map<String, ThrustCurveMotor> byDigest = new LinkedHashMap<>();
		File dir = CompareEnv.input("sounding_rockets");
		File[] orks = dir == null ? new File[0] : dir.listFiles((d, n) -> n.endsWith(".ork"));
		Arrays.sort(orks);
		for (File ork : orks) {
			try (ZipFile zip = new ZipFile(ork)) {
				Enumeration<? extends ZipEntry> en = zip.entries();
				while (en.hasMoreElements()) {
					ZipEntry e = en.nextElement();
					if (!e.getName().startsWith("thrustcurves/")) {
						continue;
					}
					String file = e.getName().substring("thrustcurves/".length());
					String digest = file.contains(".") ? file.substring(0, file.lastIndexOf('.')) : file;
					if (byDigest.containsKey(digest)) {
						continue;
					}
					byte[] content;
					try (InputStream in = zip.getInputStream(e)) {
						content = in.readAllBytes();
					}
					for (ThrustCurveMotor.Builder b : new GeneralMotorLoader()
							.load(new java.io.ByteArrayInputStream(content), file)) {
						b.setDigest(digest);
						byDigest.put(digest, b.build());
					}
				}
			} catch (Exception ex) {
				System.out.println("[compare] embedded motors of " + ork + ": " + ex);
			}
		}
		return new ArrayList<>(byDigest.values());
	}

	// ---------------------------------------------------------------------------------- flying

	/** Result of one flight. */
	static final class Flown {
		double apogeeM = Double.NaN, comparedM = Double.NaN, maxMach = Double.NaN, maxVel = Double.NaN;
		double launchMassKg = Double.NaN, wallS = Double.NaN, flightTimeS = Double.NaN;
		String terminal = "", error, motor = "", atmosphere = "", importWarningText = "";
		int importWarnings, simWarnings;
		boolean tumbledBeforeApogee;
	}

	/** Barometric altimeter reading; SimVRealBenchmarkTest.pressureAltitude, copied verbatim. */
	static double pressureAltitude(double p) {
		double r = 287.05287, g = 9.80665, lapse = 0.0065;
		double p11 = 101325 * Math.pow(216.65 / 288.15, g / (lapse * r));
		if (p >= p11) {
			return 288.15 / lapse * (1 - Math.pow(p / 101325, lapse * r / g));
		}
		return 11000 + r * 216.65 / g * Math.log(p11 / p);
	}

	/** SimVRealBenchmarkTest.baroIndicatedApogee with the atmosphere the simulation flew. */
	static double baroIndicatedApogee(SimulationOptions o, double apogeeM) {
		var model = Compat.atmosphere(o);
		double h0 = o.getLaunchAltitude();
		return pressureAltitude(model.getConditions(h0 + apogeeM).getPressure())
				- pressureAltitude(model.getConditions(h0).getPressure());
	}

	/**
	 * OpenRocket Plus's RASAero launch-site atmosphere (LaunchSiteHandler.endHandler), computed
	 * from the file's LaunchSite element and set through public API. Does nothing when the file has
	 * no LaunchSite element (as the importer).
	 */
	static void applySiteAtmosphere(String cdx1Text, SimulationOptions o) throws Exception {
		DocumentBuilderFactory dbf = DocumentBuilderFactory.newInstance();
		dbf.setFeature("http://apache.org/xml/features/disallow-doctype-decl", true);
		dbf.setFeature(XMLConstants.FEATURE_SECURE_PROCESSING, true);
		Document d = dbf.newDocumentBuilder()
				.parse(new java.io.ByteArrayInputStream(cdx1Text.getBytes(StandardCharsets.UTF_8)));
		NodeList sites = d.getElementsByTagName("LaunchSite");
		if (sites.getLength() == 0) {
			return;
		}
		Element site = (Element) sites.item(0);
		double filePressure = 0;
		double fileTemperature = Double.NaN;
		NodeList p = site.getElementsByTagName("Pressure");
		if (p.getLength() > 0) {
			filePressure = Math.max(0, Double.parseDouble(p.item(0).getTextContent().trim())
					/ RASAeroCommonConstants.OPENROCKET_TO_RASAERO_PRESSURE);
		}
		NodeList t = site.getElementsByTagName("Temperature");
		if (t.getLength() > 0) {
			fileTemperature = RASAeroCommonConstants
					.RASAERO_TO_OPENROCKET_TEMPERATURE(Double.parseDouble(t.item(0).getTextContent().trim()));
		}
		ExtendedISAModel standard = new ExtendedISAModel();
		double altitude = o.getLaunchAltitude();
		double standardStation = standard.getConditions(altitude).getPressure();
		double station = filePressure > 0 ? filePressure * standardStation / ExtendedISAModel.STANDARD_PRESSURE
				: standardStation;
		double temperature = Double.isNaN(fileTemperature) ? standard.getConditions(altitude).getTemperature()
				: fileTemperature;
		o.setISAAtmosphere(false);
		o.setLaunchTemperature(temperature);
		o.setLaunchPressure(station);
	}

	static String readText(File f) throws IOException {
		return Files.readString(f.toPath(), StandardCharsets.ISO_8859_1);
	}

	/**
	 * Imports a RASAero file (CDX1, or ALX1 transcribed to CDX1) and flies its first simulation
	 * with the settings of SimVRealBenchmarkTest / RASAeroPublishedComparisonTest.
	 */
	static Flown flyRasaero(File rocketFile, Mode mode, boolean baro, long timeoutMs) {
		Flown r = new Flown();
		try {
			File cdx1 = rocketFile;
			String text;
			if (Alx1Transcriber.isAlx1(rocketFile)) {
				text = Alx1Transcriber.alx1ToCdx1(rocketFile);
				File dir = new File(CompareEnv.outDir(), "alx1-transcribed");
				dir.mkdirs();
				String n = rocketFile.getName();
				cdx1 = new File(dir, n.substring(0, n.lastIndexOf('.')) + ".CDX1");
				Files.writeString(cdx1.toPath(), text, StandardCharsets.UTF_8);
			} else {
				text = readText(rocketFile);
			}
			GeneralRocketLoader loader = new GeneralRocketLoader(cdx1);
			OpenRocketDocument doc = loader.load();
			r.importWarnings = loader.getWarnings().size();
			r.importWarningText = loader.getWarnings().toString().replace('\n', ' ');
			if (doc.getSimulations().isEmpty()) {
				r.error = "no simulation in rocket file";
				return r;
			}
			Simulation sim = doc.getSimulations().get(0);
			SimulationOptions o = sim.getOptions();
			o.setTimeStep(0.05);
			o.setMaximumStepAngle(Math.toRadians(3));
			o.setMaxSimulationTime(2400);
			o.setRandomSeed((int) SEED);
			if (mode == Mode.BENCH) {
				applySiteAtmosphere(text, o);
			}
			describe(doc.getRocket().getSelectedConfiguration(), r);
			r.atmosphere = describeAtmosphere(o);
			run(sim, r, timeoutMs);
			if (r.error == null) {
				r.comparedM = baro ? baroIndicatedApogee(o, r.apogeeM) : r.apogeeM;
			}
		} catch (Throwable e) {
			r.error = e.getClass().getSimpleName() + ": " + e.getMessage();
		}
		return r;
	}

	static String describeAtmosphere(SimulationOptions o) {
		return o.isISAAtmosphere()
				? CompareEnv.fmt("ISA from %.0f m", o.getLaunchAltitude())
				: CompareEnv.fmt("%.0f m %.2f K %.0f Pa", o.getLaunchAltitude(), o.getLaunchTemperature(),
						o.getLaunchPressure());
	}

	static void describe(FlightConfiguration config, Flown r) {
		try {
			r.launchMassKg = MassCalculator.calculateLaunch(config).getMass();
			StringBuilder sb = new StringBuilder();
			for (MotorConfiguration mc : config.getActiveMotors()) {
				Motor m = mc.getMotor();
				sb.append(CompareEnv.fmt("%s It=%.0f m0=%.4f; ", m.getDesignation(), m.getTotalImpulseEstimate(),
						m.getLaunchMass()));
			}
			r.motor = sb.length() == 0 ? "NO MOTOR" : sb.toString().trim();
		} catch (Throwable e) {
			r.motor = "describe failed: " + e;
		}
	}

	/** Runs a simulation in its own thread with a wall-clock timeout and records the outcome. */
	static void run(Simulation sim, Flown r, long timeoutMs, SimulationListener... listeners) throws Exception {
		Throwable[] failure = new Throwable[1];
		long[] ns = new long[1];
		Thread t = new Thread(() -> {
			long t0 = System.nanoTime();
			try {
				sim.simulate(listeners);
			} catch (Throwable e) {
				failure[0] = e;
			}
			ns[0] = System.nanoTime() - t0;
		});
		t.start();
		t.join(timeoutMs);
		if (t.isAlive()) {
			t.interrupt();
			r.error = "TIMEOUT > " + timeoutMs / 1000 + " s";
			return;
		}
		r.wallS = ns[0] * 1e-9;
		FlightData data = sim.getSimulatedData();
		if (failure[0] != null) {
			boolean cutoff = failure[0].getMessage() != null && failure[0].getMessage().contains(ApogeeCutoff.MARKER);
			if (data != null && data.getBranchCount() > 0 && Double.isFinite(data.getMaxAltitude())
					&& data.getMaxAltitude() > 1000.0) {
				// SoundingRocketCorpusV2Test keeps a captured apogee of an ascent-only cutoff (and of a
				// descent failure above 1 km and 10 % of the record; the caller checks the 10 %).
				r.terminal = cutoff ? "ASCENT-ONLY-CUTOFF" : "DESCENT-FAILURE: " + failure[0].getMessage();
			} else {
				r.error = "simulation failed: " + failure[0];
				return;
			}
		}
		if (data == null || data.getBranchCount() == 0 || !(data.getMaxAltitude() > 0)) {
			r.error = "no flight data";
			return;
		}
		r.apogeeM = data.getMaxAltitude();
		r.maxMach = data.getMaxMachNumber();
		r.maxVel = data.getMaxVelocity();
		r.flightTimeS = data.getFlightTime();
		r.simWarnings = sim.getSimulatedWarnings() == null ? 0 : sim.getSimulatedWarnings().size();
		if (r.terminal.isEmpty()) {
			r.terminal = terminalState(sim, data);
		}
		FlightDataBranch b0 = data.getBranch(0);
		FlightEvent tumble = b0.getFirstEvent(FlightEvent.Type.TUMBLE);
		FlightEvent apogee = b0.getFirstEvent(FlightEvent.Type.APOGEE);
		r.tumbledBeforeApogee = tumble != null && (apogee == null || tumble.getTime() < apogee.getTime());
	}

	/** SimVRealBenchmarkTest.describeTerminalState. */
	static String terminalState(Simulation sim, FlightData data) {
		for (int b = 0; b < data.getBranchCount(); b++) {
			FlightEvent abort = data.getBranch(b).getFirstEvent(FlightEvent.Type.SIM_ABORT);
			if (abort != null && abort.getData() instanceof SimulationAbort a) {
				return CompareEnv.fmt("ABORT:%s@%.1fs", a.getCause().name(), abort.getTime());
			}
		}
		double maxTime = sim.getOptions().getMaxSimulationTime();
		double tol = Math.max(1.0e-6, sim.getOptions().getTimeStep());
		for (int b = 0; b < data.getBranchCount(); b++) {
			FlightEvent end = data.getBranch(b).getLastEvent(FlightEvent.Type.SIMULATION_END);
			if (end != null && data.getBranch(b).getLastEvent(FlightEvent.Type.GROUND_HIT) == null
					&& end.getTime() >= maxTime - tol) {
				return CompareEnv.fmt("MAXTIME@%.0fs", end.getTime());
			}
		}
		return "";
	}

	/** SoundingRocketCorpusV2Test.ApogeeCutoffListener. */
	static final class ApogeeCutoff extends AbstractSimulationListener {
		static final String MARKER = "ASCENT-ONLY-CUTOFF";
		private final boolean enabled;
		private boolean apogeeReached = false;
		private double apogeeTime = Double.NaN;

		ApogeeCutoff(boolean enabled) {
			this.enabled = enabled;
		}

		@Override
		public boolean handleFlightEvent(SimulationStatus status, FlightEvent event) throws SimulationException {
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

	/** SoundingRocketCorpusV2Test.LauncherExitVelocityListener. */
	static final class LauncherExitVelocity extends AbstractSimulationListener {
		private final double velocityMps;

		LauncherExitVelocity(double velocityMps) {
			this.velocityMps = velocityMps;
		}

		@Override
		public void startSimulation(SimulationStatus status) {
			if (velocityMps > 0) {
				status.setRocketVelocity(status.getRocketOrientationQuaternion().rotate(new Coordinate(0, 0, velocityMps)));
			}
		}
	}

	/** SoundingRocketCorpusV2Test.simulate for one corpus flight. */
	static Flown flySounding(FlightCases.Sounding spec, Mode mode) {
		Flown r = new Flown();
		try {
			File ork = new File(CompareEnv.input("sounding_rockets"), spec.ork);
			GeneralRocketLoader loader = new GeneralRocketLoader(ork);
			OpenRocketDocument doc = loader.load();
			r.importWarnings = loader.getWarnings().size();
			r.importWarningText = loader.getWarnings().toString().replace('\n', ' ');
			Rocket rocket = doc.getRocket();
			for (FlightConfigurationId fcid : rocket.getIds()) {
				if (fcid != null && rocket.getFlightConfiguration(fcid).hasMotors()) {
					rocket.setSelectedConfiguration(fcid);
					break;
				}
			}
			rocket.getSelectedConfiguration().setAllStages();
			Simulation sim;
			if (doc.getSimulations().isEmpty()) {
				sim = new Simulation(doc, rocket);
				doc.addSimulation(sim);
			} else {
				sim = doc.getSimulations().get(0);
			}
			sim.setFlightConfigurationId(rocket.getSelectedConfiguration().getFlightConfigurationID());
			SimulationOptions o = sim.getOptions();
			o.setTimeStep(spec.ascentOnly ? 0.05 : 0.02);
			o.setMaximumStepAngle(Math.toRadians(spec.ascentOnly ? 5.0 : 3.0));
			o.setMaxSimulationTime(spec.ascentOnly ? 320.0 : 900.0);
			o.setRandomSeed((int) SEED);
			o.setLaunchRodAngle(Math.toRadians(spec.angleDeg));
			o.setLaunchAltitude(spec.altitudeM);
			if (mode == Mode.BENCH) {
				// SoundingRocketCorpusV2Test: standard atmosphere from the launch site up.
				o.setISAAtmosphere(true);
			}
			String nozzle = "";
			for (int stage = 0; stage < spec.nozzleExitDiametersM.length; stage++) {
				nozzle = Compat.setNozzleExitDiameterForStage(o, stage, spec.nozzleExitDiametersM[stage]) ? "nozzle exit set"
						: "nozzle exit (pressure thrust) not available";
			}
			describe(rocket.getSelectedConfiguration(), r);
			r.atmosphere = describeAtmosphere(o) + (nozzle.isEmpty() ? "" : "; " + nozzle);
			run(sim, r, spec.ascentOnly ? 90_000L : 600_000L, new ApogeeCutoff(spec.ascentOnly),
					new LauncherExitVelocity(spec.launcherExitVelocityMps));
			if (r.error == null && (r.terminal.startsWith("DESCENT-FAILURE") || r.terminal.startsWith("ASCENT-ONLY"))
					&& !(r.apogeeM * M_TO_FT > spec.realFt * 0.10)) {
				r.error = "simulation failed before apogee: " + r.terminal;
			}
			if (r.error == null) {
				r.comparedM = r.apogeeM;
			}
		} catch (Throwable e) {
			r.error = e.getClass().getSimpleName() + ": " + e.getMessage();
		}
		return r;
	}

	// ---------------------------------------------------------------------------------- runners

	static <T> List<T> parallel(List<Callable<T>> tasks, int threads) throws Exception {
		ExecutorService pool = Executors.newFixedThreadPool(Math.max(1, threads));
		try {
			List<Future<T>> f = new ArrayList<>();
			for (Callable<T> c : tasks) {
				f.add(pool.submit(c));
			}
			List<T> out = new ArrayList<>();
			for (Future<T> x : f) {
				out.add(x.get());
			}
			return out;
		} finally {
			pool.shutdownNow();
		}
	}

	static void install(Mode mode, List<ThrustCurveMotor> motors) {
		System.out.println(CompareEnv.fmt("[compare] %s mode %s: %d motors", Compat.VARIANT, mode, motors.size()));
		Compat.installInjector(mode == Mode.DEFAULTS, motors);
		// Load the importer's motor list once, before any flight runs concurrently.
		RASAeroMotorsLoader.getMotorFromRASAero("none  (none)", new WarningSet());
	}

	static final String FLOWN_HEADER = "geometric_apogee_ft,compared_apogee_ft,err_pct,geometric_err_pct,max_mach,"
			+ "max_velocity_mps,flight_time_s,status,wall_s,launch_mass_kg,motor,atmosphere,import_warnings,sim_warnings,"
			+ "import_warning_text";

	static String flownCsv(Flown r, double realFt) {
		if (r.error != null) {
			return CompareEnv.fmt(",,,,,,,%s,,%s,%s,%s,%d,,%s", CompareEnv.csv("ERROR: " + r.error),
					fmtD(r.launchMassKg, "%.4f"), CompareEnv.csv(r.motor), CompareEnv.csv(r.atmosphere), r.importWarnings,
					CompareEnv.csv(r.importWarningText));
		}
		double geo = r.apogeeM * M_TO_FT, cmp = r.comparedM * M_TO_FT;
		return CompareEnv.fmt("%.1f,%.1f,%.3f,%.3f,%.3f,%.1f,%.1f,%s,%.3f,%s,%s,%s,%d,%d,%s", geo, cmp,
				100 * (cmp - realFt) / realFt, 100 * (geo - realFt) / realFt, r.maxMach, r.maxVel, r.flightTimeS,
				CompareEnv.csv(r.terminal.isEmpty() ? "ok" : r.terminal), r.wallS, fmtD(r.launchMassKg, "%.4f"),
				CompareEnv.csv(r.motor), CompareEnv.csv(r.atmosphere), r.importWarnings, r.simWarnings,
				CompareEnv.csv(r.importWarningText));
	}

	static String fmtD(double v, String f) {
		return Double.isFinite(v) ? CompareEnv.fmt(f, v) : "";
	}

	// ---------------------------------------------------------------------------------- tests

	@Test
	void simvreal() throws Exception {
		File dir = CompareEnv.data("simvreal/RasAero Sims");
		if (dir == null) {
			System.out.println("[compare] simvreal/ not found; set -PcompareData");
			return;
		}
		List<ThrustCurveMotor> motors = rasaeroMotors();
		for (Mode mode : modes()) {
			install(mode, motors);
			List<FlightCases.SimVReal> cases = FlightCases.simVReal();
			List<Callable<Flown>> tasks = new ArrayList<>();
			for (FlightCases.SimVReal c : cases) {
				tasks.add(() -> flyRasaero(new File(dir, c.cdx1()), mode, "Baro".equals(c.record()), 120_000));
			}
			List<Flown> res = parallel(tasks, CompareEnv.threads());
			try (PrintWriter w = CompareEnv.writer("simvreal_" + mode.name().toLowerCase(Locale.ROOT) + ".csv")) {
				w.println("program,mode,rocket,cdx1,record,dev_lock,real_apogee_ft,rasaero2_cdx1_ft,rasaero2_err_pct,"
						+ FLOWN_HEADER);
				for (int i = 0; i < cases.size(); i++) {
					FlightCases.SimVReal c = cases.get(i);
					w.println(CompareEnv.fmt("%s,%s,%s,%s,%s,%s,%.0f,%.0f,%.3f,", Compat.VARIANT,
							mode.name().toLowerCase(Locale.ROOT), CompareEnv.csv(c.name()), CompareEnv.csv(c.cdx1()),
							c.record(), FlightCases.DEVELOPMENT_LOCK.contains(c.name()) ? "dev-lock" : "holdout",
							c.realFt(), c.rasaeroFt(), 100 * (c.rasaeroFt() - c.realFt()) / c.realFt())
							+ flownCsv(res.get(i), c.realFt()));
				}
			}
			summarize("SimVReal " + mode, res, cases.stream().map(FlightCases.SimVReal::realFt).toList());
		}
	}

	@Test
	void published() throws Exception {
		if (CompareEnv.data("simvreal/RasAero Sims") == null) {
			System.out.println("[compare] simvreal/ not found; set -PcompareData");
			return;
		}
		List<ThrustCurveMotor> motors = rasaeroMotors();
		List<FlightCases.Published> flights = FlightCases.published();
		for (Mode mode : modes()) {
			install(mode, motors);
			List<Callable<Flown>> tasks = new ArrayList<>();
			for (FlightCases.Published f : flights) {
				File input = f.input().isBlank() ? null : CompareEnv.data(f.input());
				tasks.add(() -> {
					if (input == null) {
						return null;
					}
					return flyRasaero(input, mode, f.baro(), f.name().startsWith("MESOS") ? 900_000 : 120_000);
				});
			}
			List<Flown> res = parallel(tasks, CompareEnv.threads());
			List<Flown> flownOnly = new ArrayList<>();
			List<Double> reals = new ArrayList<>();
			try (PrintWriter w = CompareEnv.writer("published_" + mode.name().toLowerCase(Locale.ROOT) + ".csv")) {
				w.println("program,mode,idx,flight,set,record,input,real_apogee_ft,rasaero_published_ft,"
						+ "rasaero_published_err_pct,rasaero2_cdx1_ft," + FLOWN_HEADER);
				for (int i = 0; i < flights.size(); i++) {
					FlightCases.Published f = flights.get(i);
					Flown r = res.get(i);
					String head = CompareEnv.fmt("%s,%s,%d,%s,%s,%s,%s,%.0f,%.0f,%.3f,%s,", Compat.VARIANT,
							mode.name().toLowerCase(Locale.ROOT), f.idx(), CompareEnv.csv(f.name()), f.set(), f.record(),
							CompareEnv.csv(f.input()), f.realFt(), f.rasFt(), 100 * (f.rasFt() - f.realFt()) / f.realFt(),
							f.ras2Cdx1Ft() == null ? "" : CompareEnv.fmt("%.0f", f.ras2Cdx1Ft()));
					if (r == null) {
						w.println(head + ",,,,,,," + CompareEnv.csv("SKIPPED: " + f.notes()) + ",,,,,,,");
					} else {
						w.println(head + flownCsv(r, f.realFt()));
						flownOnly.add(r);
						reals.add(f.realFt());
					}
				}
			}
			summarize("Published table " + mode, flownOnly, reals);
		}
	}

	@Test
	void sounding() throws Exception {
		List<FlightCases.Sounding> specs = FlightCases.sounding();
		List<ThrustCurveMotor> motors = embeddedMotors();
		for (Mode mode : modes()) {
			install(mode, motors);
			List<Callable<Flown>> tasks = new ArrayList<>();
			for (FlightCases.Sounding s : specs) {
				tasks.add(() -> flySounding(s, mode));
			}
			List<Flown> res = parallel(tasks, CompareEnv.threads());
			try (PrintWriter w = CompareEnv.writer("sounding_" + mode.name().toLowerCase(Locale.ROOT) + ".csv")) {
				w.println("program,mode,set,vehicle,ork,source,calculated_reference,real_apogee_ft,"
						+ FLOWN_HEADER + ",tumbled_before_apogee");
				for (int i = 0; i < specs.size(); i++) {
					FlightCases.Sounding s = specs.get(i);
					w.println(CompareEnv.fmt("%s,%s,%s,%s,%s,%s,%b,%.0f,", Compat.VARIANT,
							mode.name().toLowerCase(Locale.ROOT), s.set, CompareEnv.csv(s.vehicle), s.ork,
							CompareEnv.csv(s.source), s.calculatedReference, s.realFt) + flownCsv(res.get(i), s.realFt)
							+ "," + res.get(i).tumbledBeforeApogee);
				}
			}
			summarize("Sounding " + mode, res, specs.stream().map(s -> s.realFt).toList());
		}
	}

	/**
	 * Wall time per simulation: the SimVReal corpus flown {@code -PcompareTimingPasses} times
	 * (default 3) one flight at a time in one JVM, bench mode; the first pass warms the JIT and is
	 * reported separately.
	 */
	@Test
	void timing() throws Exception {
		File dir = CompareEnv.data("simvreal/RasAero Sims");
		if (dir == null) {
			System.out.println("[compare] simvreal/ not found; set -PcompareData");
			return;
		}
		int passes = Integer.parseInt(CompareEnv.setting("timingPasses", "3"));
		install(Mode.BENCH, rasaeroMotors());
		List<FlightCases.SimVReal> cases = FlightCases.simVReal();
		try (PrintWriter w = CompareEnv.writer("timing_simvreal.csv")) {
			w.println("program,pass,rocket,wall_s,geometric_apogee_ft,max_mach,status");
			for (int p = 1; p <= passes; p++) {
				double total = 0;
				for (FlightCases.SimVReal c : cases) {
					Flown r = flyRasaero(new File(dir, c.cdx1()), Mode.BENCH, false, 300_000);
					total += Double.isFinite(r.wallS) ? r.wallS : 0;
					w.println(CompareEnv.fmt("%s,%d,%s,%.4f,%.1f,%.3f,%s", Compat.VARIANT, p, CompareEnv.csv(c.name()),
							r.wallS, r.apogeeM * M_TO_FT, r.maxMach,
							CompareEnv.csv(r.error != null ? "ERROR: " + r.error : r.terminal.isEmpty() ? "ok" : r.terminal)));
					w.flush();
				}
				System.out.println(CompareEnv.fmt("[compare] timing pass %d: %.2f s for %d flights", p, total, cases.size()));
			}
		}
	}

	/**
	 * Diagnostic: zero-alpha CD, CNa and CP of every imported RASAero rocket (launch configuration,
	 * the calculator's default sea-level conditions) on a Mach grid, and the flight events of the
	 * bench-mode flight. Explains apogee differences; scores nothing.
	 */
	@Test
	void diagnostics() throws Exception {
		if (CompareEnv.data("simvreal/RasAero Sims") == null) {
			return;
		}
		install(Mode.BENCH, rasaeroMotors());
		double[] machs = { 0.3, 0.5, 0.8, 0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5 };
		try (PrintWriter w = CompareEnv.writer("diagnostics_aero.csv");
				PrintWriter ev = CompareEnv.writer("diagnostics_events.csv")) {
			w.println("program,flight,mach,cd,cd_friction,cd_pressure,cd_base,cna,cp_x_m,ref_length_m");
			ev.println("program,flight,branch,event,time_s,altitude_m");
			for (FlightCases.Published f : FlightCases.published()) {
				File input = f.input().isBlank() ? null : CompareEnv.data(f.input());
				if (input == null) {
					continue;
				}
				File cdx1 = input;
				if (Alx1Transcriber.isAlx1(input)) {
					cdx1 = new File(new File(CompareEnv.outDir(), "alx1-transcribed"),
							input.getName().substring(0, input.getName().lastIndexOf('.')) + ".CDX1");
					Files.writeString(cdx1.toPath(), Alx1Transcriber.alx1ToCdx1(input), StandardCharsets.UTF_8);
				}
				OpenRocketDocument doc = new GeneralRocketLoader(cdx1).load();
				FlightConfiguration config = doc.getRocket().getSelectedConfiguration();
				var calc = new info.openrocket.core.aerodynamics.BarrowmanCalculator();
				for (double m : machs) {
					var fc = new info.openrocket.core.aerodynamics.FlightConditions(config);
					fc.setMach(m);
					fc.setAOA(0);
					var forces = calc.getAerodynamicForces(config, fc, new WarningSet());
					w.println(CompareEnv.fmt("%s,%s,%.2f,%.5f,%.5f,%.5f,%.5f,%.4f,%.5f,%.5f", Compat.VARIANT,
							CompareEnv.csv(f.name()), m, forces.getCD(), forces.getFrictionCD(), forces.getPressureCD(),
							forces.getBaseCD(), AeroCompat.cpWeight(forces), AeroCompat.cpX(forces),
							config.getReferenceLength()));
				}
				Simulation sim = doc.getSimulations().get(0);
				SimulationOptions o = sim.getOptions();
				o.setTimeStep(0.05);
				o.setMaximumStepAngle(Math.toRadians(3));
				o.setMaxSimulationTime(2400);
				o.setRandomSeed((int) SEED);
				applySiteAtmosphere(readText(cdx1), o);
				Flown r = new Flown();
				run(sim, r, 900_000);
				FlightData data = sim.getSimulatedData();
				for (int b = 0; data != null && b < data.getBranchCount(); b++) {
					FlightDataBranch br = data.getBranch(b);
					for (FlightEvent e : br.getEvents()) {
						if (e.getType() == FlightEvent.Type.ALTITUDE) {
							continue;
						}
						ev.println(CompareEnv.fmt("%s,%s,%d,%s,%.3f,", Compat.VARIANT, CompareEnv.csv(f.name()), b,
								e.getType().name(), e.getTime()));
					}
				}
			}
		}
	}

	static void summarize(String label, List<Flown> res, List<Double> reals) {
		double abs = 0, mean = 0;
		int n = 0, w10 = 0, w5 = 0, err = 0, abnormal = 0;
		for (int i = 0; i < res.size(); i++) {
			Flown r = res.get(i);
			if (r == null) {
				continue;
			}
			if (r.error != null) {
				err++;
				continue;
			}
			if (!r.terminal.isEmpty() && !r.terminal.startsWith("ASCENT-ONLY")) {
				abnormal++;
			}
			double e = 100 * (r.comparedM * M_TO_FT - reals.get(i)) / reals.get(i);
			abs += Math.abs(e);
			mean += e;
			w10 += Math.abs(e) < 10 ? 1 : 0;
			w5 += Math.abs(e) < 5 ? 1 : 0;
			n++;
		}
		System.out.println(CompareEnv.fmt("[compare] %s %s: n=%d MAE %.2f%% mean %+.2f%% <10%% %d <5%% %d errors %d abnormal %d",
				Compat.VARIANT, label, n, abs / Math.max(1, n), mean / Math.max(1, n), w10, w5, err, abnormal));
	}
}
