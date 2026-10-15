package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import javax.xml.XMLConstants;
import javax.xml.parsers.DocumentBuilderFactory;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceLock;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.Node;
import org.w3c.dom.NodeList;

import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.file.motor.RASPMotorLoader;
import info.openrocket.core.file.rasaero.RASAeroMotorsLoader;
import info.openrocket.core.logging.SimulationAbort;
import info.openrocket.core.masscalc.MassCalculator;
import info.openrocket.core.masscalc.RigidBody;
import info.openrocket.core.motor.Motor;
import info.openrocket.core.motor.MotorConfiguration;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.simulation.FlightData;
import info.openrocket.core.simulation.FlightEvent;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.TestRepo;

/**
 * Hold-out comparison against RASAero II's own published apogee-accuracy table
 * (https://www.rasaero.com/comparisons-alt.htm, "RASAero II Comparisons with Altitude Data";
 * 36 flights, "Average Error = 3.47%, 80.6% of Flights Error &lt; 10%, 41.7% of Flights Error &lt; 5%").
 *
 * <p>The flight list, the measured apogees and RASAero's published predictions are tabulated in
 * {@value #METADATA} (transcribed from the public web page, which a copy of is in
 * {@code simvreal/Docs/RASAero II Comparisons with Altitude Data.pdf}). Each flight is flown in
 * ORP from a published RASAero rocket file already in the {@code simvreal/} validation tree:
 * <ul>
 * <li>CDX1 (RASAero II) files are imported with ORP's own RASAero importer, exactly as
 * {@link SimVRealBenchmarkTest} does (same loader, step, step angle, max time, seed, and the
 * same barometric-record comparison through {@link SimVRealBenchmarkTest#baroIndicatedApogee}).</li>
 * <li>ALX1 files (the original RASAero's file format; for six flights this is the only published
 * rocket file) are first transcribed field for field into the CDX1 schema by
 * {@link #alx1ToCdx1}, then imported the same way. {@link #testAlx1TranscriptionMatchesPairedCdx1}
 * checks the transcription on every rocket published in both formats.</li>
 * </ul>
 * Flights with no published rocket file are reported as skipped with the reason from the metadata.
 * Nothing here is used to choose any model constant: it is a pure hold-out report, so there are no
 * accuracy gates, only a check that every modelled flight flies and ends normally.
 *
 * <p>Results go to {@value #RESULTS} under {@code core/build/test-output/} (to the tracked tree
 * with {@code -Psweeps}). Run with
 * {@code ./gradlew :core:test --tests '*RASAeroPublishedComparisonTest' -Pslow -Pverbose}.
 * The class skips cleanly when the metadata or the {@code simvreal/} rocket files are absent.
 */
@ResourceLock("AERO_CPU_HEAVY")
@Tag("slow")
public class RASAeroPublishedComparisonTest extends BaseTestCase {

	static final String METADATA = "paper/data/csv/rasaero_published_altitude_2026_10_15.csv";
	static final String RESULTS = "paper/data/csv/rasaero_published_orp_results_2026_10_15.csv";

	private static final String RASP_ENG_PATH = "simvreal/rasp.eng";
	private static final String MESOS_DIR = "simvreal/Docs/Mesos";
	private static final String[] MESOS_MOTORS = { "M787_Expanded_Nozzle_Sea_Level.eng", "O4374_Sea_Level.eng" };
	private static final double M_TO_FT = 3.28084;

	@BeforeAll
	static void loadMotors() {
		// Same motor binding as SimVRealBenchmarkTest (rasp.eng into a cleared cache) plus the two
		// MESOS motors, as SimVRealValidationTest/testMesosFlight load them. No designation in the
		// MESOS files occurs in rasp.eng, so the extra files cannot change any other flight's motor.
		RASAeroMotorsLoader.clearAllMotors();
		File rasp = TestRepo.find(RASP_ENG_PATH);
		if (rasp != null) {
			loadEng(rasp);
		}
		for (String m : MESOS_MOTORS) {
			File f = TestRepo.find(MESOS_DIR + "/" + m);
			if (f != null) {
				loadEng(f);
			}
		}
	}

	@AfterAll
	static void clearMotors() {
		RASAeroMotorsLoader.clearAllMotors();
	}

	private static void loadEng(File file) {
		try (InputStream stream = new FileInputStream(file)) {
			for (ThrustCurveMotor.Builder b : new RASPMotorLoader().load(stream, file.getName())) {
				try {
					RASAeroMotorsLoader.addMotorToCache(b.build());
				} catch (Exception ignored) {
					// same policy as SimVRealBenchmarkTest: unbuildable entries are skipped
				}
			}
		} catch (IOException e) {
			TestLog.println("Could not load " + file + ": " + e.getMessage());
		}
	}

	// ------------------------------------------------------------------------------------------
	// Metadata
	// ------------------------------------------------------------------------------------------

	/** One row of the published table plus our bookkeeping columns. */
	record Flight(int idx, String name, String motors, String record, double realFt, double rasFt,
			boolean inCorpus, String set, String input, Double ras2Cdx1Ft, Double ras1Alx1Ft, String notes) {

		double rasErrorPct() {
			return 100.0 * (rasFt - realFt) / realFt;
		}

		boolean baro() {
			return "Baro".equals(record);
		}
	}

	static List<Flight> readMetadata(File csv) throws IOException {
		List<Flight> flights = new ArrayList<>();
		List<String> lines = Files.readAllLines(csv.toPath(), StandardCharsets.UTF_8);
		for (String line : lines.subList(1, lines.size())) {
			if (line.isBlank()) {
				continue;
			}
			String[] c = line.split(",", -1);
			assertEquals(15, c.length, "metadata row must have 15 fields: " + line);
			flights.add(new Flight(Integer.parseInt(c[0]), c[1], c[2], c[5], Double.parseDouble(c[6]),
					Double.parseDouble(c[7]), "yes".equals(c[9]), c[10], c[11], parseOpt(c[12]), parseOpt(c[13]),
					c[14]));
		}
		return flights;
	}

	private static Double parseOpt(String s) {
		return s.isBlank() ? null : Double.parseDouble(s);
	}

	// ------------------------------------------------------------------------------------------
	// Flying one rocket file
	// ------------------------------------------------------------------------------------------

	/** Result of one ORP flight. */
	static final class Flown {
		double apogeeM = Double.NaN;
		double comparedFt = Double.NaN;
		double maxMach = Double.NaN;
		String terminal = "";
		String error;
		String motorInfo = "";
		String massInfo = "";
		String geometry = "";
		double windMs;
	}

	/**
	 * Imports {@code rocketFile} (CDX1, or ALX1 transcribed to CDX1) and flies it with the
	 * SimVRealBenchmarkTest settings. Barometric records are compared as the reading of a
	 * standard-atmosphere altimeter zeroed on the pad, every other record as the geometric apogee.
	 */
	static Flown fly(File rocketFile, boolean baro, long timeoutMs) {
		return fly(rocketFile, baro, timeoutMs, 0, null);
	}

	/**
	 * As {@link #fly(File, boolean, long)}; for the diagnostic sensitivities only, an ALX1 launch
	 * lug can be given an assumed length and the imported options can be altered.
	 */
	static Flown fly(File rocketFile, boolean baro, long timeoutMs, double alx1LugLengthIn,
			java.util.function.Consumer<info.openrocket.core.simulation.SimulationOptions> tweak) {
		Flown r = new Flown();
		try {
			File cdx1 = rocketFile;
			if (isAlx1(rocketFile)) {
				cdx1 = new File(TestRepo.reportDir("rasaero-published"), stem(rocketFile) + ".CDX1");
				Files.writeString(cdx1.toPath(), alx1ToCdx1(rocketFile, alx1LugLengthIn), StandardCharsets.UTF_8);
			}
			OpenRocketDocument doc = new GeneralRocketLoader(cdx1).load();
			if (doc.getSimulations().isEmpty()) {
				r.error = "no simulation in rocket file";
				return r;
			}
			Simulation sim = doc.getSimulations().get(0);
			sim.getOptions().setTimeStep(0.05);
			sim.getOptions().setMaximumStepAngle(Math.toRadians(3));
			sim.getOptions().setMaxSimulationTime(2400);
			sim.getOptions().setRandomSeed(SimVRealBenchmarkTest.BENCHMARK_RANDOM_SEED);
			r.windMs = sim.getOptions().getAverageWindModel().getAverage();
			if (tweak != null) {
				tweak.accept(sim.getOptions());
			}

			FlightConfiguration config = doc.getRocket().getSelectedConfiguration();
			r.motorInfo = describeMotors(config);
			RigidBody launch = MassCalculator.calculateLaunch(config);
			RigidBody burnout = MassCalculator.calculateBurnout(config);
			FlightConditions fc = new FlightConditions(config);
			fc.setMach(0.3);
			fc.setAOA(0);
			double cp = new BarrowmanCalculator()
					.getAerodynamicForces(config, fc, new info.openrocket.core.logging.WarningSet()).getCP().getX();
			double cgLaunch = launch.getCenterOfMass().getX();
			r.massInfo = String.format(Locale.ROOT, "launch %.3f lb  burnout %.3f lb  CG %.2f in  margin(M0.3) %.2f cal",
					launch.getMass() / 0.45359237, burnout.getMass() / 0.45359237, cgLaunch / 0.0254,
					(cp - cgLaunch) / config.getReferenceLength());
			r.geometry = describeGeometry(config);

			Throwable[] failure = new Throwable[1];
			Thread t = new Thread(() -> {
				try {
					sim.simulate();
				} catch (Throwable e) {
					failure[0] = e;
				}
			});
			t.start();
			t.join(timeoutMs);
			if (t.isAlive()) {
				t.interrupt();
				r.error = "TIMEOUT > " + timeoutMs / 1000 + " s";
				return r;
			}
			if (failure[0] != null) {
				r.error = "simulation failed: " + failure[0];
				return r;
			}
			FlightData data = sim.getSimulatedData();
			if (data == null || data.getBranchCount() == 0 || data.getMaxAltitude() <= 0) {
				r.error = "no flight data";
				return r;
			}
			r.apogeeM = data.getMaxAltitude();
			r.comparedFt = (baro ? SimVRealBenchmarkTest.baroIndicatedApogee(sim.getOptions(), r.apogeeM) : r.apogeeM)
					* M_TO_FT;
			r.maxMach = data.getMaxMachNumber();
			r.terminal = describeTerminalState(sim, data);
		} catch (Exception e) {
			r.error = e.getClass().getSimpleName() + ": " + e.getMessage();
		}
		return r;
	}

	private static String describeMotors(FlightConfiguration config) {
		StringBuilder sb = new StringBuilder();
		for (MotorConfiguration mc : config.getActiveMotors()) {
			Motor m = mc.getMotor();
			String mfr = m instanceof ThrustCurveMotor tcm ? tcm.getManufacturer().getSimpleName() : "?";
			sb.append(String.format(Locale.ROOT, "%s (%s) It=%.0f Ns launch=%.4f kg prop=%.4f kg tb=%.2f s; ",
					m.getDesignation(), mfr, m.getTotalImpulseEstimate(), m.getLaunchMass(),
					m.getLaunchMass() - m.getBurnoutMass(), m.getBurnTimeEstimate()));
		}
		return sb.length() == 0 ? "NO MOTOR" : sb.toString().trim();
	}

	private static String describeGeometry(FlightConfiguration config) {
		StringBuilder sb = new StringBuilder();
		for (RocketComponent c : config.getRocket()) {
			if (c instanceof FinSet f) {
				sb.append(String.format(Locale.ROOT, " fins n=%d LE=%.3f in root=%.3f area=%.2f t=%.4f",
						f.getFinCount(), f.getComponentLocations()[0].getX() / 0.0254, f.getLength() / 0.0254,
						f.getPlanformArea() / 0.0254 / 0.0254, f.getThickness() / 0.0254));
			}
		}
		return String.format(Locale.ROOT, "L=%.3f in Dref=%.3f in", config.getLength() / 0.0254,
				config.getReferenceLength() / 0.0254) + sb;
	}

	private static String describeTerminalState(Simulation sim, FlightData data) {
		for (int b = 0; b < data.getBranchCount(); b++) {
			FlightEvent abort = data.getBranch(b).getFirstEvent(FlightEvent.Type.SIM_ABORT);
			if (abort != null && abort.getData() instanceof SimulationAbort a) {
				return String.format(Locale.ROOT, "ABORT:%s@%.1fs", a.getCause().name(), abort.getTime());
			}
		}
		double maxTime = sim.getOptions().getMaxSimulationTime();
		double tol = Math.max(1.0e-6, sim.getOptions().getTimeStep());
		for (int b = 0; b < data.getBranchCount(); b++) {
			FlightEvent end = data.getBranch(b).getLastEvent(FlightEvent.Type.SIMULATION_END);
			if (end != null && data.getBranch(b).getLastEvent(FlightEvent.Type.GROUND_HIT) == null
					&& end.getTime() >= maxTime - tol) {
				return String.format(Locale.ROOT, "MAXTIME@%.0fs", end.getTime());
			}
		}
		return "";
	}

	// ------------------------------------------------------------------------------------------
	// The comparison
	// ------------------------------------------------------------------------------------------

	@Test
	void testPublishedTable() throws Exception {
		File meta = TestRepo.require(METADATA);
		assumeTrue(TestRepo.find("simvreal/RasAero Sims") != null, "simvreal/ rocket files not present, skipping");
		List<Flight> flights = readMetadata(meta);
		assertEquals(36, flights.size(), "the published table has 36 flights");

		Map<Flight, Flown> flown = new LinkedHashMap<>();
		List<Flight> skipped = new ArrayList<>();
		for (Flight f : flights) {
			File input = f.input().isBlank() ? null : TestRepo.find(f.input());
			if (input == null) {
				skipped.add(f);
				continue;
			}
			long timeout = f.name().startsWith("MESOS") ? 900_000 : 120_000;
			flown.put(f, fly(input, f.baro(), timeout));
		}

		TestLog.println();
		TestLog.println("=".repeat(150));
		TestLog.println("RASAero II published apogee table (rasaero.com/comparisons-alt.htm) vs ORP");
		TestLog.println("=".repeat(150));
		TestLog.printf("%-3s %-40s %-8s %-9s %9s %9s %9s %8s %8s  %s%n", "#", "Flight", "Set", "Record", "Real",
				"RASAero", "ORP", "RAS err", "ORP err", "Notes");
		Path out = TestRepo.output(RESULTS);
		int problems = 0;
		try (BufferedWriter w = Files.newBufferedWriter(out, StandardCharsets.UTF_8)) {
			w.write("idx,flight,set,record,real_apogee_ft,rasaero_published_ft,rasaero_published_err_pct,"
					+ "orp_geometric_apogee_ft,orp_compared_apogee_ft,orp_err_pct,orp_max_mach,rasaero2_cdx1_err_pct,status\n");
			for (Flight f : flights) {
				Flown r = flown.get(f);
				String status;
				double orpErr = Double.NaN;
				if (r == null) {
					status = "SKIPPED: " + f.notes();
				} else if (r.error != null) {
					status = "ERROR: " + r.error;
					problems++;
				} else {
					orpErr = 100.0 * (r.comparedFt - f.realFt()) / f.realFt();
					status = r.terminal.isEmpty() ? "ok" : r.terminal;
					if (!r.terminal.isEmpty() && !f.name().startsWith("MESOS")) {
						problems++;
					}
				}
				Double ras2Err = f.ras2Cdx1Ft() == null ? null : 100.0 * (f.ras2Cdx1Ft() - f.realFt()) / f.realFt();
				TestLog.printf(Locale.ROOT, "%-3d %-40s %-8s %-9s %9.0f %9.0f %9s %+7.2f%% %8s  %s%n", f.idx(),
						f.name(), f.set(), f.record(), f.realFt(), f.rasFt(),
						r == null || r.error != null ? "-" : String.format(Locale.ROOT, "%.0f", r.comparedFt),
						f.rasErrorPct(), Double.isNaN(orpErr) ? "-" : String.format(Locale.ROOT, "%+7.2f%%", orpErr),
						status);
				if (r != null && TestLog.verbose()) {
					TestLog.printf("      motor: %s%n      mass: %s%n      geometry: %s%n", r.motorInfo, r.massInfo,
							r.geometry);
				}
				w.write(String.format(Locale.ROOT, "%d,%s,%s,%s,%.0f,%.0f,%.2f,%s,%s,%s,%s,%s,%s%n", f.idx(),
						f.name(), f.set(), f.record(), f.realFt(), f.rasFt(), f.rasErrorPct(),
						r == null || r.error != null ? "" : String.format(Locale.ROOT, "%.0f", r.apogeeM * M_TO_FT),
						r == null || r.error != null ? "" : String.format(Locale.ROOT, "%.0f", r.comparedFt),
						Double.isNaN(orpErr) ? "" : String.format(Locale.ROOT, "%.2f", orpErr),
						r == null || r.error != null ? "" : String.format(Locale.ROOT, "%.2f", r.maxMach),
						ras2Err == null ? "" : String.format(Locale.ROOT, "%.2f", ras2Err),
						status.replace(',', ';')));
			}
		}

		// ---- statistics ----
		List<Double> rasAll = new ArrayList<>();
		for (Flight f : flights) {
			rasAll.add(f.rasErrorPct());
		}
		TestLog.println("-".repeat(150));
		TestLog.println("Statistics (signed error = (predicted - measured) / measured; 'within' uses |error| < limit, as the page does)");
		TestLog.printf("%-66s %4s %8s %8s %8s %8s%n", "", "n", "MAE", "mean", "<10%", "<5%");
		printStats("RASAero published, all 36 flights", rasAll);
		printSubset("modelled (overlap + new)", flown, f -> true);
		printSubset("overlap with the SimVReal corpus", flown, f -> "overlap".equals(f.set()));
		printSubset("new (not in the SimVReal corpus)", flown, f -> "new".equals(f.set()));
		printSubset("new, single-stage CDX1/ALX1 only (no MESOS)", flown,
				f -> "new".equals(f.set()) && !f.name().startsWith("MESOS"));
		List<Double> rasSkipped = new ArrayList<>();
		for (Flight f : skipped) {
			rasSkipped.add(f.rasErrorPct());
		}
		printStats("RASAero published, skipped flights only", rasSkipped);
		TestLog.println("Skipped flights:");
		for (Flight f : skipped) {
			TestLog.printf("  #%d %s: %s%n", f.idx(), f.name(), f.notes());
		}
		TestLog.println("Results written to " + out);
		TestLog.println("=".repeat(150));

		assertEquals(0, problems, "every modelled single-stage flight must fly and end normally");
	}

	private interface FlightFilter {
		boolean test(Flight f);
	}

	private static void printSubset(String label, Map<Flight, Flown> flown, FlightFilter filter) {
		List<Double> ras = new ArrayList<>();
		List<Double> orp = new ArrayList<>();
		List<Double> ras2 = new ArrayList<>();
		List<Double> orpGeo = new ArrayList<>();
		for (Map.Entry<Flight, Flown> e : flown.entrySet()) {
			Flight f = e.getKey();
			Flown r = e.getValue();
			if (!filter.test(f) || r.error != null) {
				continue;
			}
			ras.add(f.rasErrorPct());
			orp.add(100.0 * (r.comparedFt - f.realFt()) / f.realFt());
			orpGeo.add(100.0 * (r.apogeeM * M_TO_FT - f.realFt()) / f.realFt());
			if (f.ras2Cdx1Ft() != null) {
				ras2.add(100.0 * (f.ras2Cdx1Ft() - f.realFt()) / f.realFt());
			}
		}
		printStats("RASAero published, " + label, ras);
		printStats("ORP, " + label, orp);
		printStats("ORP geometric apogee for every record, " + label, orpGeo);
		if (!ras2.isEmpty() && ras2.size() == ras.size()) {
			printStats("RASAero II CDX1-embedded, " + label, ras2);
		}
	}

	static double[] stats(List<Double> signed) {
		int n = signed.size();
		double abs = 0, mean = 0, w10 = 0, w5 = 0;
		for (double e : signed) {
			abs += Math.abs(e);
			mean += e;
			w10 += Math.abs(e) < 10 ? 1 : 0;
			w5 += Math.abs(e) < 5 ? 1 : 0;
		}
		return new double[] { n, abs / n, mean / n, 100 * w10 / n, 100 * w5 / n };
	}

	private static void printStats(String label, List<Double> signed) {
		if (signed.isEmpty()) {
			return;
		}
		double[] s = stats(signed);
		TestLog.printf(Locale.ROOT, "%-66s %4d %7.2f%% %+7.2f%% %7.1f%% %7.1f%%%n", label, (int) s[0], s[1], s[2], s[3],
				s[4]);
	}

	// ------------------------------------------------------------------------------------------
	// ALX1 (original RASAero) -> CDX1 (RASAero II) transcription
	// ------------------------------------------------------------------------------------------

	static boolean isAlx1(File f) {
		return f.getName().toLowerCase(Locale.ROOT).endsWith(".alx1");
	}

	private static String stem(File f) {
		String n = f.getName();
		int dot = n.lastIndexOf('.');
		return dot < 0 ? n : n.substring(0, dot);
	}

	/**
	 * Transcribes an original-RASAero ALX1 rocket file (a .NET SOAP serialization of RocketClass,
	 * FinClass, FinCanClass, BoatTailClass, LaunchSiteClass and RecoveryClass) into the RASAero II
	 * CDX1 schema so ORP's own importer can read it. The mapping copies values; the only
	 * conventions are the ones every file published in both formats shows (see
	 * {@link #testAlx1TranscriptionMatchesPairedCdx1}):
	 * <ul>
	 * <li>nose shape names "Ogive" and "Conic" are "Tangent Ogive" and "Conical" in CDX1;</li>
	 * <li>the ALX1 fin position {@code OffsetfromNose} is the fin leading edge from the nose tip,
	 * the CDX1 fin {@code Location} is the leading edge measured forward from the aft end of the
	 * part carrying it (the body tube, or the fin can, which ends where the body tube ends and
	 * overlaps it by its own length);</li>
	 * <li>rail guides, launch lugs and launch shoes sit on the fin can when there is one;</li>
	 * <li>a boattail is written both as the body-tube boattail fields and as a BoatTail part.</li>
	 * </ul>
	 * Fields ALX1 does not carry stay unset: an ALX1 CG of 0 means "not entered" and is left out (ORP
	 * then uses the CG of its component model), and an ALX1 launch lug has a diameter but no length,
	 * which ORP's importer (like RASAero II) treats as no lug.
	 */
	static String alx1ToCdx1(File alx1) throws Exception {
		return alx1ToCdx1(alx1, 0);
	}

	/** As {@link #alx1ToCdx1(File)} with an assumed launch-lug length (inches; diagnostics only). */
	static String alx1ToCdx1(File alx1, double lugLengthIn) throws Exception {
		DocumentBuilderFactory dbf = DocumentBuilderFactory.newInstance();
		dbf.setNamespaceAware(true);
		dbf.setFeature("http://apache.org/xml/features/disallow-doctype-decl", true);
		dbf.setFeature(XMLConstants.FEATURE_SECURE_PROCESSING, true);
		dbf.setExpandEntityReferences(false);
		Document d = dbf.newDocumentBuilder().parse(alx1);

		Element rocket = classElement(d, "RocketClass");
		Element fin = classElement(d, "FinClass");
		Element finCan = classElement(d, "FinCanClass");
		Element boatTail = classElement(d, "BoatTailClass");
		Element site = classElement(d, "LaunchSiteClass");
		Element rec = classElement(d, "RecoveryClass");

		double nc = num(rocket, "NC_length");
		double bt = num(rocket, "BodyTubeLength");
		double dia = num(rocket, "MaxDiameter");
		double btEnd = nc + bt;
		boolean hasFinCan = finCan != null && num(finCan, "Length") > 0;
		double finLocation = btEnd - num(fin, "OffsetfromNose");
		double btLen = boatTail == null ? 0 : num(boatTail, "Length");
		double nozzle = num(rocket, "NozzleDiameter");
		double cg = num(rocket, "CGLoc");

		String shape = text(rocket, "NC_type");
		if ("Ogive".equals(shape)) {
			shape = "Tangent Ogive";
		} else if ("Conic".equals(shape)) {
			shape = "Conical";
		}

		String attach = "<LaunchLugDiameter>" + fmt(num(rocket, "LaunchLugdiameter")) + "</LaunchLugDiameter>"
				+ "<LaunchLugLength>" + fmt(lugLengthIn) + "</LaunchLugLength>"
				+ "<RailGuideDiameter>" + fmt(num(rocket, "RailGuideDiameter")) + "</RailGuideDiameter>"
				+ "<RailGuideHeight>" + fmt(num(rocket, "RailGuideHeight")) + "</RailGuideHeight>"
				+ "<LaunchShoeArea>" + fmt(num(rocket, "LaunchShoeArea")) + "</LaunchShoeArea>";
		String noAttach = "<LaunchLugDiameter>0</LaunchLugDiameter><LaunchLugLength>0</LaunchLugLength>"
				+ "<RailGuideDiameter>0</RailGuideDiameter><RailGuideHeight>0</RailGuideHeight>"
				+ "<LaunchShoeArea>0</LaunchShoeArea>";
		String finXml = "<Fin><Count>" + (int) Math.round(num(fin, "Count")) + "</Count><Chord>" + fmt(num(fin, "RootChord"))
				+ "</Chord><Span>" + fmt(num(fin, "Span")) + "</Span><SweepDistance>" + fmt(num(fin, "SweepDistance"))
				+ "</SweepDistance><TipChord>" + fmt(num(fin, "TipChord")) + "</TipChord><Thickness>"
				+ fmt(num(fin, "Thickness")) + "</Thickness><LERadius>" + fmt(num(fin, "LERadius"))
				+ "</LERadius><Location>" + fmt(finLocation) + "</Location><AirfoilSection>"
				+ esc(text(fin, "Airfoiltype")) + "</AirfoilSection><FX1>" + fmt(num(fin, "FX1")) + "</FX1><FX3>"
				+ fmt(num(fin, "FX3")) + "</FX3></Fin>";

		StringBuilder x = new StringBuilder();
		x.append("<RASAeroDocument>\n<FileVersion>2</FileVersion>\n<RocketDesign>\n");
		x.append("<NoseCone><PartType>NoseCone</PartType><Length>").append(fmt(nc)).append("</Length><Diameter>")
				.append(fmt(dia)).append("</Diameter><Shape>").append(esc(shape)).append("</Shape><BluntRadius>")
				.append(fmt(num(rocket, "NC_BluntRadius"))).append("</BluntRadius><Location>0</Location></NoseCone>\n");
		x.append("<BodyTube><PartType>BodyTube</PartType><Length>").append(fmt(bt)).append("</Length><Diameter>")
				.append(fmt(dia)).append("</Diameter>").append(hasFinCan ? noAttach : attach).append("<Location>")
				.append(fmt(nc)).append("</Location><BoattailLength>").append(fmt(btLen))
				.append("</BoattailLength><BoattailRearDiameter>")
				.append(fmt(btLen > 0 ? num(boatTail, "Diameter") : 0))
				.append("</BoattailRearDiameter><BoattailOffset>0</BoattailOffset><Overhang>0</Overhang>")
				.append(hasFinCan ? "" : finXml).append("</BodyTube>\n");
		if (hasFinCan) {
			double fcLen = num(finCan, "Length");
			x.append("<FinCan><PartType>FinCan</PartType><Length>").append(fmt(fcLen)).append("</Length><Diameter>")
					.append(fmt(num(finCan, "OuterDiameter"))).append("</Diameter><InsideDiameter>").append(fmt(dia))
					.append("</InsideDiameter>").append(attach).append("<Location>").append(fmt(btEnd))
					.append("</Location><ShoulderLength>").append(fmt(num(finCan, "ShoulderLength")))
					.append("</ShoulderLength><Offset>").append(fmt(-fcLen)).append("</Offset>").append(finXml)
					.append("</FinCan>\n");
		}
		if (btLen > 0) {
			x.append("<BoatTail><PartType>BoatTail</PartType><Length>").append(fmt(btLen)).append("</Length><Diameter>")
					.append(fmt(dia)).append("</Diameter><RearDiameter>").append(fmt(num(boatTail, "Diameter")))
					.append("</RearDiameter><Location>").append(fmt(btEnd)).append("</Location></BoatTail>\n");
		}
		x.append("<Surface>").append(esc(text(rocket, "SurfaceFinish"))).append("</Surface><CP>0</CP>");
		x.append("<ModifiedBarrowman>").append(bool(text(rocket, "barrowman"))).append("</ModifiedBarrowman>");
		x.append("<Turbulence>").append(bool(text(rocket, "turbulence"))).append("</Turbulence>");
		x.append("<SustainerNozzle>").append(fmt(nozzle)).append("</SustainerNozzle><Booster1Nozzle>0</Booster1Nozzle>")
				.append("<Booster2Nozzle>0</Booster2Nozzle><UseBooster1>False</UseBooster1><UseBooster2>False</UseBooster2>");
		x.append("<Comments>Transcribed by ORP from ").append(esc(alx1.getName())).append("</Comments>\n</RocketDesign>\n");

		x.append("<LaunchSite><Altitude>").append(fmt(num(site, "Altitude"))).append("</Altitude><Pressure>")
				.append(fmt(num(site, "Pressure"))).append("</Pressure><RodAngle>").append(fmt(num(site, "RodAngle")))
				.append("</RodAngle><RodLength>").append(fmt(num(site, "RodLength"))).append("</RodLength><Temperature>")
				.append(fmt(num(site, "Temperature"))).append("</Temperature><WindSpeed>")
				.append(fmt(num(site, "WindSpeed"))).append("</WindSpeed></LaunchSite>\n");

		List<String> events = array(d, rec, "Events");
		List<String> types = array(d, rec, "EventTypes");
		List<String> devices = array(d, rec, "DeviceType");
		List<String> sizes = array(d, rec, "Size");
		List<String> alts = array(d, rec, "Altitude");
		x.append("<Recovery>");
		for (int i = 0; i < 2; i++) {
			int n = i + 1;
			x.append("<Altitude").append(n).append('>').append(get(alts, i, "1000")).append("</Altitude").append(n).append('>');
			x.append("<DeviceType").append(n).append('>').append(esc(get(devices, i, "None"))).append("</DeviceType").append(n).append('>');
			x.append("<Event").append(n).append('>').append(bool(get(events, i, "False"))).append("</Event").append(n).append('>');
			x.append("<Size").append(n).append('>').append(get(sizes, i, "1")).append("</Size").append(n).append('>');
			x.append("<EventType").append(n).append('>').append(esc(get(types, i, "None"))).append("</EventType").append(n).append('>');
			x.append("<CD").append(n).append(">1.33</CD").append(n).append('>');
		}
		x.append("</Recovery>\n<MachAlt />\n");

		x.append("<SimulationList><Simulation><SustainerEngine>").append(esc(text(rocket, "EngineName")))
				.append("</SustainerEngine><SustainerLaunchWt>").append(fmt(num(rocket, "TotalWeight")))
				.append("</SustainerLaunchWt><SustainerNozzleDiameter>").append(fmt(nozzle))
				.append("</SustainerNozzleDiameter>");
		if (cg > 0) {
			x.append("<SustainerCG>").append(fmt(cg)).append("</SustainerCG>");
		}
		x.append("<SustainerIgnitionDelay>0</SustainerIgnitionDelay><Booster1LaunchWt>0</Booster1LaunchWt>"
				+ "<Booster1SeparationDelay>0</Booster1SeparationDelay><Booster1IgnitionDelay>0</Booster1IgnitionDelay>"
				+ "<Booster1CG>0</Booster1CG><Booster1NozzleDiameter>0</Booster1NozzleDiameter>"
				+ "<IncludeBooster1>False</IncludeBooster1><Booster2LaunchWt>0</Booster2LaunchWt>"
				+ "<Booster2Delay>0</Booster2Delay><Booster2CG>0</Booster2CG><Booster2NozzleDiameter>0</Booster2NozzleDiameter>"
				+ "<IncludeBooster2>False</IncludeBooster2></Simulation></SimulationList>\n</RASAeroDocument>\n");
		return x.toString();
	}

	private static Element classElement(Document d, String localName) {
		NodeList nl = d.getElementsByTagNameNS("*", localName);
		return nl.getLength() == 0 ? null : (Element) nl.item(0);
	}

	private static Element child(Element parent, String name) {
		if (parent == null) {
			return null;
		}
		for (Node n = parent.getFirstChild(); n != null; n = n.getNextSibling()) {
			if (n instanceof Element e && name.equals(e.getLocalName() != null ? e.getLocalName() : e.getNodeName())) {
				return e;
			}
		}
		return null;
	}

	private static String text(Element parent, String name) {
		Element e = child(parent, name);
		return e == null ? "" : e.getTextContent().trim();
	}

	private static double num(Element parent, String name) {
		String t = text(parent, name);
		return t.isEmpty() ? 0 : Double.parseDouble(t);
	}

	/** Items of the SOAP array referenced by {@code href} from {@code parent}'s child {@code name}. */
	private static List<String> array(Document d, Element parent, String name) {
		List<String> out = new ArrayList<>();
		Element ref = child(parent, name);
		if (ref == null) {
			return out;
		}
		String id = ref.getAttribute("href").replace("#", "");
		NodeList arrays = d.getElementsByTagNameNS("*", "Array");
		for (int i = 0; i < arrays.getLength(); i++) {
			Element a = (Element) arrays.item(i);
			if (id.equals(a.getAttribute("id"))) {
				for (Node n = a.getFirstChild(); n != null; n = n.getNextSibling()) {
					if (n instanceof Element item) {
						out.add(item.getTextContent().trim());
					}
				}
			}
		}
		return out;
	}

	private static String get(List<String> l, int i, String def) {
		return i < l.size() && !l.get(i).isEmpty() ? l.get(i) : def;
	}

	private static String bool(String s) {
		return "true".equalsIgnoreCase(s) ? "True" : "False";
	}

	private static String fmt(double v) {
		return Double.toString(v);
	}

	private static String esc(String s) {
		return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;");
	}

	// ------------------------------------------------------------------------------------------
	// Transcription check on the rockets published in both formats
	// ------------------------------------------------------------------------------------------

	/**
	 * Every rocket published both as an ALX1 and as a CDX1 is flown both ways. The transcription is
	 * right when the imported launch mass, fin position and total length agree; the apogees differ
	 * only where the two published files themselves differ (the CDX1 carries a CG the ALX1 lacks,
	 * or a value edited for RASAero II), which this test prints.
	 */
	@Test
	void testAlx1TranscriptionMatchesPairedCdx1() throws Exception {
		File dir = TestRepo.find("simvreal/RasAero Sims");
		assumeTrue(dir != null, "simvreal/ rocket files not present, skipping");
		File[] alx = dir.listFiles((p, n) -> n.toLowerCase(Locale.ROOT).endsWith(".alx1"));
		assumeTrue(alx != null && alx.length > 0, "no ALX1 files");
		java.util.Arrays.sort(alx);
		TestLog.println();
		TestLog.println("ALX1 transcription vs the paired CDX1 (geometric apogee, ft)");
		TestLog.printf("%-24s %9s %9s %8s  %s%n", "Rocket", "CDX1", "ALX1", "delta", "mass / geometry (CDX1 | ALX1)");
		int pairs = 0;
		List<String> mismatches = new ArrayList<>();
		for (File a : alx) {
			File c = new File(dir, stem(a) + ".CDX1");
			if (!c.exists()) {
				continue;
			}
			pairs++;
			Flown fc = fly(c, false, 120_000);
			Flown fa = fly(a, false, 120_000);
			double delta = 100.0 * (fa.apogeeM - fc.apogeeM) / fc.apogeeM;
			TestLog.printf(Locale.ROOT, "%-24s %9.0f %9.0f %+7.2f%%  %s | %s%n", stem(a), fc.apogeeM * M_TO_FT,
					fa.apogeeM * M_TO_FT, delta, fc.massInfo + "; " + fc.geometry, fa.massInfo + "; " + fa.geometry);
			if ("NO MOTOR".equals(fa.motorInfo) && !"NO MOTOR".equals(fc.motorInfo)) {
				// The two published files name the motor differently (e.g. Proteus 6: "P9381 (Loki-EX)"
				// in the ALX1, "P9381 (LR-EX)" in the CDX1 and rasp.eng); not a transcription error.
				TestLog.printf("%-24s ALX1 motor name does not bind (CDX1 motor: %s); geometry %s%n", "", fc.motorInfo,
						fc.geometry.equals(fa.geometry) ? "matches" : "DIFFERS");
				if (!fc.geometry.equals(fa.geometry)) {
					mismatches.add(stem(a) + " geometry: " + fc.geometry + " vs " + fa.geometry);
				}
			} else if (fc.error != null || fa.error != null) {
				mismatches.add(stem(a) + ": " + fc.error + " / " + fa.error);
			} else if (!fc.geometry.equals(fa.geometry)) {
				mismatches.add(stem(a) + " geometry: " + fc.geometry + " vs " + fa.geometry);
			}
		}
		TestLog.println("pairs: " + pairs + ", geometry mismatches: " + mismatches);
		assertTrue(pairs > 0, "no ALX1/CDX1 pairs found");
		assertTrue(mismatches.isEmpty(), "ALX1 transcription differs from the paired CDX1: " + mismatches);
	}

	// ------------------------------------------------------------------------------------------
	// Input sensitivities (diagnostic; never feed back into the headline numbers or the model)
	// ------------------------------------------------------------------------------------------

	/**
	 * The thrust curve of rasp.eng's "J125 (Hist)" entry with the propellant and total masses of
	 * the TMT-certified AeroTech J125 single-use motor (633.92 g / 1288 g, ThrustCurve.org, as in
	 * ORP's bundled motor database). The rasp.eng entry, which the original RASAero used too,
	 * gives 1.644 g / 2.425 g, so that motor burns off no propellant.
	 */
	private static final String J125_CERTIFIED_MASS_ENG = """
			J125 54 334 0 0.63392 1.288 Hist
			0.02 212.091
			0.07 238.87
			0.24 224.546
			0.49 221.655
			0.71 224.546
			0.98 228.372
			1.17 235.044
			1.95 233.131
			2.25 223.568
			2.68 212.091
			3.19 193.943
			3.59 178.641
			4.03 162.405
			4.46 142.388
			5.25 110.85
			5.8 87.897
			6.34 66.857
			6.88 52.578
			7.56 37.276
			8 33.451
			8.44 24.866
			8.98 18.149
			9.31 11.476
			9.46 5.738
			9.61 5.738
			9.8 0
			;
			""";

	/**
	 * How much three input questions found in the published files move ORP's apogee:
	 * (1) the wind entered in the file (the original RASAero did not fly a weathercocking
	 * trajectory the way ORP's 6-DOF does), (2) the J125 (Hist) motor that loses no mass, and
	 * (3) the ALX1 launch lugs whose length is not given (an assumed 4 in, two lugs, as RASAero II
	 * places them). Nothing is gated; the numbers are for the results note.
	 */
	@Test
	@Tag("diagnostic")
	void testInputSensitivities() throws Exception {
		File meta = TestRepo.require(METADATA);
		assumeTrue(TestRepo.find("simvreal/RasAero Sims") != null, "simvreal/ rocket files not present, skipping");
		List<Flight> flights = readMetadata(meta);
		TestLog.println();
		TestLog.println("Input sensitivities (ORP compared apogee, ft; error vs the measured apogee)");
		TestLog.printf("%-40s %-28s %9s %8s %9s %8s%n", "Flight", "Variant", "Baseline", "err", "Variant", "err");
		try {
			for (Flight f : flights) {
				File input = f.input().isBlank() ? null : TestRepo.find(f.input());
				if (input == null || f.name().startsWith("MESOS")) {
					continue;
				}
				Flown base = fly(input, f.baro(), 120_000);
				if (base.error != null) {
					continue;
				}
				baselineFlights.put(f.idx(), base);
				if (base.windMs > 0) {
					report(f, "wind 0 (file " + String.format(Locale.ROOT, "%.1f", base.windMs / 0.44704) + " mph)", base,
							fly(input, f.baro(), 120_000, 0, o -> o.getAverageWindModel().setAverage(0)));
				}
				if (isAlx1(input) && hasLaunchLug(alx1ToCdx1(input))) {
					report(f, "launch lugs 2 x 4 in (assumed)", base, fly(input, f.baro(), 120_000, 4.0, null));
				}
			}
			// The J125 (Hist) flights with the certified J125 masses: that motor must bind first.
			RASAeroMotorsLoader.clearAllMotors();
			for (ThrustCurveMotor.Builder b : new RASPMotorLoader().load(
					new java.io.ByteArrayInputStream(J125_CERTIFIED_MASS_ENG.getBytes(StandardCharsets.US_ASCII)),
					"j125_certified_mass.eng")) {
				RASAeroMotorsLoader.addMotorToCache(b.build());
			}
			loadMotorsAfterFirst();
			for (Flight f : flights) {
				if (f.motors().equals("J125") && TestRepo.find(f.input()) != null) {
					Flown base = baselineFlights.get(f.idx());
					report(f, "J125 prop 633.9 g / total 1288 g", base,
							fly(TestRepo.find(f.input()), f.baro(), 120_000));
				}
			}
		} finally {
			RASAeroMotorsLoader.clearAllMotors();
			loadMotors();
		}
	}

	private final Map<Integer, Flown> baselineFlights = new LinkedHashMap<>();

	private void report(Flight f, String variant, Flown base, Flown v) {
		double eb = 100.0 * (base.comparedFt - f.realFt()) / f.realFt();
		double ev = 100.0 * (v.comparedFt - f.realFt()) / f.realFt();
		TestLog.printf(Locale.ROOT, "%-40s %-28s %9.0f %+7.2f%% %9.0f %+7.2f%%%s%n", f.name(), variant, base.comparedFt, eb,
				v.comparedFt, ev, v.error == null ? "" : "  " + v.error);
		TestLog.printf("%-40s   baseline: %s%n%-40s   variant:  %s%n", "", base.massInfo, "", v.massInfo);
	}

	private static boolean hasLaunchLug(String cdx1) {
		java.util.regex.Matcher m = java.util.regex.Pattern.compile("<LaunchLugDiameter>([^<]*)<").matcher(cdx1);
		while (m.find()) {
			if (Double.parseDouble(m.group(1)) > 0) {
				return true;
			}
		}
		return false;
	}

	/** rasp.eng and the MESOS motors, appended after whatever the cache already holds. */
	private static void loadMotorsAfterFirst() {
		File rasp = TestRepo.find(RASP_ENG_PATH);
		if (rasp != null) {
			loadEng(rasp);
		}
		for (String m : MESOS_MOTORS) {
			File f = TestRepo.find(MESOS_DIR + "/" + m);
			if (f != null) {
				loadEng(f);
			}
		}
	}
}
