package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.TestRepo;
import info.openrocket.core.util.ValidationLedger;

/**
 * Basic Finner pitch damping {@code Cmq + Cm_alpha-dot} against both kinds of reference, side by
 * side and with a separate error per reference:
 * <ol>
 *   <li><b>Free-flight range data</b>: Dupuis &amp; Hathaway, DREV-TM-9703 (DTIC ADA636861),
 *       Tables VII-IX ({@code paper/data/csv/ada636861_basic_finner_cmq.csv}); CG 5.50 calibres.
 *       The model is evaluated at each shot's rms yaw sqrt(DBSQ), as in
 *       {@link BasicFinnerCmqBenchmarkTest}.</li>
 *   <li><b>Planar-pitching CFD</b>: Bhagwandin &amp; Sahu, ARL-TR-6725 (DTIC ADA592550),
 *       Table A-1, ANF, forced planar oscillation of 0.25 deg
 *       ({@code paper/data/csv/bhagwandin_sahu_2013_anf_aff_cmq.csv}); same CG; the model at zero
 *       yaw (the CFD amplitude). Its values are interpolated linearly in Mach where they are set
 *       beside the range groups.</li>
 * </ol>
 * The lunar-coning CFD of the same ARL report (Table A-1) is printed beside the planar CFD as a
 * diagnostic; it is not a target.
 * <p>
 * <b>Why two references.</b> The equations of motion of a 3- or 6-DOF simulator use the
 * quasi-steady derivative of a planar pitching motion, which is what the model represents and what
 * the planar CFD computes. A range reduction fits a linear damping coefficient to the measured
 * epicyclic (coning) motion of the free flight, so it also absorbs motion-dependent and nonlinear
 * effects. From M 1.8 up the two agree within the scatter of the shots (planar CFD within 1-27 %
 * of the range groups, 12 % on average), but at M 1.05-1.12 the range data lie about 30 % below
 * the planar CFD, and only the coning CFD reproduces them (-319 at M 1.08 against the range
 * group's -322; planar -478). The model sits 10-18 % above the planar CFD there and therefore
 * 40-86 % above the range data. SUPERSONIC_MODELING.md, Section 10a, records the decision.
 *
 * <h2>Measured (2026-10-15)</h2>
 * <pre>
 *                                               points  MAPE    gate
 * range, per shot (quality ok)                   47     20.1 %  21.0 %
 * range, Table IX multi-fit groups                8     16.4 %  17.5 %
 * planar CFD ARL-TR-6725, all Mach (0.5-4.5)     13      9.1 %  10.0 %
 * planar CFD ARL-TR-6725, M >= 1.1                9     11.2 %  12.0 %
 * M 1.05-1.26 band, range shots and group         9     60.0 %  62.0 %   (model above the data)
 * M 1.05-1.26 band, planar CFD (M 1.08, 1.11)     2     14.2 %  max 20 % (measured max 18.4 %)
 * </pre>
 * Each gate locks the present agreement: it sits a little above the measured value, so a change
 * that worsens either comparison fails; a change that improves one should lower its gate.
 */
public class BasicFinnerPitchDampingReferencesTest {

	private static final double D = 0.030;
	/** ADA636861 Table I and ARL-TR-6725: CG 5.50 calibres from the nose. */
	private static final double CG_RANGE_AND_ARL = 5.50 * D;

	private static final String RANGE_CSV = "paper/data/csv/ada636861_basic_finner_cmq.csv";
	private static final String ARL_CSV = "paper/data/csv/bhagwandin_sahu_2013_anf_aff_cmq.csv";

	/** Transonic band in which the range data and the planar CFD disagree. */
	private static final double BAND_LOW_MACH = 1.05;
	private static final double BAND_HIGH_MACH = 1.26;

	// Gates (measured 2026-10-15 in brackets)
	private static final double RANGE_PER_SHOT_MAPE_GATE = 21.0;        // [20.1]
	private static final double RANGE_GROUP_MAPE_GATE = 17.5;           // [16.4]
	private static final double PLANAR_CFD_MAPE_GATE = 10.0;            // [9.1]
	private static final double PLANAR_CFD_SUPERSONIC_MAPE_GATE = 12.0; // [11.2]
	private static final double BAND_RANGE_MAPE_GATE = 62.0;            // [60.0]
	private static final double BAND_PLANAR_MAX_ERROR_GATE = 20.0;      // [18.4]

	private record RangePoint(String shot, double mach, double value, String table, double dbsq, boolean ok) {
	}

	/** ARL-TR-6725 Table A-1, ANF: planar-pitching and lunar-coning Cmq + Cm_alpha-dot. */
	private record ArlPoint(double mach, double planar, double coning) {
	}

	private static List<RangePoint> range;
	private static List<ArlPoint> arl;
	private static final Map<String, Double> ORP_CACHE = new HashMap<>();

	@BeforeAll
	static void setup() throws IOException {
		Application.setInjector(Guice.createInjector(new ServicesForTesting(), new PluginModule()));
		range = loadRange();
		arl = loadArl();
		assertFalse(range.isEmpty() || arl.isEmpty(), "reference data parsed");
	}

	// ------------------------------------------------------------------
	// Reference data
	// ------------------------------------------------------------------

	private static List<String[]> csvRows(String path) throws IOException {
		List<String[]> rows = new ArrayList<>();
		boolean header = false;
		try (BufferedReader r = Files.newBufferedReader(TestRepo.require(path).toPath(), StandardCharsets.UTF_8)) {
			String line;
			while ((line = r.readLine()) != null) {
				String t = line.trim();
				if (t.isEmpty() || t.startsWith("#")) {
					continue;
				}
				if (!header) {
					header = true;
					continue;
				}
				rows.add(t.split(",", -1));
			}
		}
		return rows;
	}

	private static List<RangePoint> loadRange() throws IOException {
		List<RangePoint> out = new ArrayList<>();
		for (String[] f : csvRows(RANGE_CSV)) {
			// shot, mach, cmq, source_table, dbsq, probable_error_pct, quality_flag
			out.add(new RangePoint(f[0], Double.parseDouble(f[1]), Double.parseDouble(f[2]), f[3],
					Double.parseDouble(f[4]), "ok".equalsIgnoreCase(f[6].trim())));
		}
		return out;
	}

	private static List<ArlPoint> loadArl() throws IOException {
		Map<Double, Double> planar = new java.util.TreeMap<>();
		Map<Double, Double> coning = new java.util.TreeMap<>();
		for (String[] f : csvRows(ARL_CSV)) {
			// geometry, fin_cant_deg, method, mach, pdm, pdf, source
			if (!"ANF".equals(f[0].trim()) || !"0".equals(f[1].trim())) {
				continue;
			}
			double mach = Double.parseDouble(f[3].trim());
			double pdm = Double.parseDouble(f[4].trim());
			if ("planar_pitching".equals(f[2].trim())) {
				planar.put(mach, pdm);
			} else if ("lunar_coning".equals(f[2].trim())) {
				coning.put(mach, pdm);
			}
		}
		List<ArlPoint> out = new ArrayList<>();
		for (Map.Entry<Double, Double> e : planar.entrySet()) {
			out.add(new ArlPoint(e.getKey(), e.getValue(), coning.getOrDefault(e.getKey(), Double.NaN)));
		}
		return out;
	}

	/** Linear interpolation of an ARL-TR-6725 column in Mach. */
	private static double interpolateArl(double mach, boolean coningColumn) {
		for (int i = 1; i < arl.size(); i++) {
			ArlPoint a = arl.get(i - 1);
			ArlPoint b = arl.get(i);
			if (mach >= a.mach() && mach <= b.mach()) {
				double t = (mach - a.mach()) / (b.mach() - a.mach());
				double va = coningColumn ? a.coning() : a.planar();
				double vb = coningColumn ? b.coning() : b.planar();
				return va + t * (vb - va);
			}
		}
		return Double.NaN;
	}

	// ------------------------------------------------------------------
	// Model
	// ------------------------------------------------------------------

	/** ORP Cmq + Cm_alpha-dot of the Basic Finner about the given CG, at the given total yaw. */
	private static double orp(double mach, double yawDeg, double cgFromNose) {
		String key = mach + "/" + yawDeg + "/" + cgFromNose;
		return ORP_CACHE.computeIfAbsent(key, k -> {
			Rocket rocket = SupersonicTestRockets.makeBasicFinner();
			FlightConfiguration config = rocket.getSelectedConfiguration();
			FlightConditions conditions = new FlightConditions(config);
			conditions.setMach(mach);
			conditions.setAOA(Math.toRadians(yawDeg));
			conditions.setPitchCenter(new Coordinate(cgFromNose, 0, 0, 0));
			// A non-zero rate makes calculateDampingMoments run; the derivative does not depend on it.
			conditions.setPitchRate(0.05);
			AerodynamicForces forces = new BarrowmanCalculator().getAerodynamicForces(config, conditions,
					new WarningSet());
			return forces.getCmq() + forces.getCmAlphaDot();
		});
	}

	private static double errPct(double model, double reference) {
		return 100.0 * (model - reference) / reference;
	}

	private static double orpAtRangeYaw(RangePoint p) {
		return orp(p.mach(), Math.sqrt(p.dbsq()), CG_RANGE_AND_ARL);
	}

	private static double orpAtZeroYaw(double mach) {
		return orp(mach, 0.0, CG_RANGE_AND_ARL);
	}

	private static boolean inBand(double mach) {
		return mach >= BAND_LOW_MACH && mach < BAND_HIGH_MACH;
	}

	/** Mean absolute error and maximum absolute error, in percent, of a list of signed errors. */
	private static double[] stats(List<Double> errors) {
		double sum = 0;
		double max = 0;
		for (double e : errors) {
			sum += Math.abs(e);
			max = Math.max(max, Math.abs(e));
		}
		return new double[] { sum / errors.size(), max, errors.size() };
	}

	// ------------------------------------------------------------------
	// Errors per reference
	// ------------------------------------------------------------------

	private static List<Double> rangeErrors(boolean groupsOnly, boolean bandOnly) {
		List<Double> out = new ArrayList<>();
		for (RangePoint p : range) {
			if (!p.ok() || (groupsOnly && !"IX".equals(p.table())) || (bandOnly && !inBand(p.mach()))) {
				continue;
			}
			out.add(errPct(orpAtRangeYaw(p), p.value()));
		}
		return out;
	}

	private static List<Double> planarErrors(double minMach, double maxMach) {
		List<Double> out = new ArrayList<>();
		for (ArlPoint p : arl) {
			if (p.mach() >= minMach && p.mach() < maxMach) {
				out.add(errPct(orpAtZeroYaw(p.mach()), p.planar()));
			}
		}
		return out;
	}

	// ------------------------------------------------------------------
	// Report
	// ------------------------------------------------------------------

	/**
	 * Prints the two per-Mach tables and the error summary per reference, and writes them to
	 * build/reports/basic-finner-damping-references/.
	 */
	@Test
	void reportBothReferencesPerMach() throws IOException {
		StringBuilder s = new StringBuilder();
		s.append("=== Basic Finner Cmq + Cm_alpha-dot: free-flight range data and planar-pitching CFD ===\n");
		s.append("CG 5.50 cal. ORP@yaw: at the range group's rms yaw sqrt(DBSQ); ORP@0: zero yaw.\n");
		s.append("ARL-TR-6725 values interpolated linearly in Mach to the range Mach.\n\n");
		s.append("Per Mach at the range data's multi-fit groups (ADA636861 Table IX):\n");
		s.append(String.format(Locale.US, "%6s %8s %8s %8s | %8s %8s %8s | %10s %10s%n",
				"Mach", "range", "ORP@yaw", "err_%", "planar", "ORP@0", "err_%", "planar/rng", "coning/rng"));

		List<String> csv = new ArrayList<>();
		csv.add("table,mach,yaw_deg,reference,reference_value,orp,err_pct,in_mape");

		for (RangePoint p : range) {
			if (!"IX".equals(p.table())) {
				continue;
			}
			double orpYaw = orpAtRangeYaw(p);
			double orp0 = orpAtZeroYaw(p.mach());
			double planar = interpolateArl(p.mach(), false);
			double coning = interpolateArl(p.mach(), true);
			s.append(String.format(Locale.US, "%6.3f %8.1f %8.1f %+8.1f | %8.1f %8.1f %+8.1f | %+9.1f%% %+9.1f%%%n",
					p.mach(), p.value(), orpYaw, errPct(orpYaw, p.value()), planar, orp0,
					errPct(orp0, planar), errPct(planar, p.value()), errPct(coning, p.value())));
		}

		s.append("\nPer Mach at the CFD points (ARL-TR-6725 Table A-1, ANF; coning is a diagnostic):\n");
		s.append(String.format(Locale.US, "%6s %8s %8s %8s | %8s %8s%n",
				"Mach", "planar", "ORP@0", "err_%", "coning", "err_%"));
		for (ArlPoint p : arl) {
			double orp0 = orpAtZeroYaw(p.mach());
			s.append(String.format(Locale.US, "%6.2f %8.1f %8.1f %+8.1f | %8.1f %+8.1f%n",
					p.mach(), p.planar(), orp0, errPct(orp0, p.planar()), p.coning(), errPct(orp0, p.coning())));
			csv.add(String.format(Locale.US, "planar_cfd_arl,%.4f,0,ARL-TR-6725 Table A-1 planar,%.2f,%.2f,%.3f,true",
					p.mach(), p.planar(), orp0, errPct(orp0, p.planar())));
			csv.add(String.format(Locale.US, "coning_cfd_arl,%.4f,0,ARL-TR-6725 Table A-1 lunar coning,%.2f,%.2f,%.3f,false",
					p.mach(), p.coning(), orp0, errPct(orp0, p.coning())));
		}
		for (RangePoint p : range) {
			double orpYaw = orpAtRangeYaw(p);
			csv.add(String.format(Locale.US, "range_%s,%.4f,%.3f,ADA636861 %s,%.2f,%.2f,%.3f,%b",
					p.table(), p.mach(), Math.sqrt(p.dbsq()), p.shot(), p.value(), orpYaw,
					errPct(orpYaw, p.value()), p.ok()));
		}

		double[] perShot = stats(rangeErrors(false, false));
		double[] groups = stats(rangeErrors(true, false));
		double[] planarAll = stats(planarErrors(0, 99));
		double[] planarSup = stats(planarErrors(1.1, 99));
		double[] bandRange = stats(rangeErrors(false, true));
		double[] bandPlanar = stats(planarErrors(BAND_LOW_MACH, BAND_HIGH_MACH));

		s.append("\nError per reference                          points   MAPE    max |err|  gate\n");
		line(s, "range, per shot (quality ok)", perShot, RANGE_PER_SHOT_MAPE_GATE);
		line(s, "range, Table IX multi-fit groups", groups, RANGE_GROUP_MAPE_GATE);
		line(s, "planar CFD ARL-TR-6725, all Mach", planarAll, PLANAR_CFD_MAPE_GATE);
		line(s, "planar CFD ARL-TR-6725, M >= 1.1", planarSup, PLANAR_CFD_SUPERSONIC_MAPE_GATE);
		line(s, String.format(Locale.US, "M %.2f-%.2f, range", BAND_LOW_MACH, BAND_HIGH_MACH), bandRange,
				BAND_RANGE_MAPE_GATE);
		line(s, String.format(Locale.US, "M %.2f-%.2f, planar CFD (gate on max)", BAND_LOW_MACH, BAND_HIGH_MACH),
				bandPlanar, BAND_PLANAR_MAX_ERROR_GATE);
		TestLog.println(s);

		Path out = TestRepo.reportDir("basic-finner-damping-references").toPath()
				.resolve("basic_finner_damping_vs_range_and_planar_cfd.csv");
		try (BufferedWriter w = Files.newBufferedWriter(out, StandardCharsets.UTF_8)) {
			w.write("# ORP Basic Finner Cmq + Cm_alpha-dot against range data (ADA636861) and planar CFD"
					+ " (ARL-TR-6725); err_pct = (orp - reference) / reference * 100\n");
			for (String row : csv) {
				w.write(row);
				w.newLine();
			}
		}
		TestLog.println("Report written to: " + out.toAbsolutePath());
	}

	private static void line(StringBuilder s, String name, double[] st, double gate) {
		s.append(String.format(Locale.US, "%-44s %4d   %5.1f %%  %6.1f %%   %5.1f %%%n",
				name, (int) st[2], st[0], st[1], gate));
	}

	// ------------------------------------------------------------------
	// Gates
	// ------------------------------------------------------------------

	@Test
	void rangeDataErrorIsLocked() {
		ValidationLedger.begin("basic-finner-damping-range");
		for (RangePoint p : range) {
			if (p.ok()) {
				ValidationLedger.point("basic-finner-damping-range", "M " + p.mach() + " table " + p.table(),
						orpAtRangeYaw(p), p.value());
			}
		}
		double[] perShot = stats(rangeErrors(false, false));
		assertEquals(47, (int) perShot[2], "quality-filtered range points");
		assertTrue(perShot[0] <= RANGE_PER_SHOT_MAPE_GATE, "range per-shot MAPE " + perShot[0]);
		double[] groups = stats(rangeErrors(true, false));
		assertEquals(8, (int) groups[2], "Table IX groups");
		assertTrue(groups[0] <= RANGE_GROUP_MAPE_GATE, "range Table IX MAPE " + groups[0]);
	}

	@Test
	void planarCfdErrorIsLocked() {
		ValidationLedger.begin("basic-finner-damping-planar-cfd");
		for (ArlPoint p : arl) {
			ValidationLedger.point("basic-finner-damping-planar-cfd", "M " + p.mach(), orpAtZeroYaw(p.mach()), p.planar());
		}
		double[] all = stats(planarErrors(0, 99));
		assertEquals(13, (int) all[2], "ARL-TR-6725 ANF planar points");
		assertTrue(all[0] <= PLANAR_CFD_MAPE_GATE, "planar CFD MAPE " + all[0]);
		double[] supersonic = stats(planarErrors(1.1, 99));
		assertEquals(9, (int) supersonic[2], "ARL-TR-6725 ANF planar points at M >= 1.1");
		assertTrue(supersonic[0] <= PLANAR_CFD_SUPERSONIC_MAPE_GATE, "planar CFD MAPE at M >= 1.1 " + supersonic[0]);
	}

	/** M 1.05-1.26: the model is far above the range data and close to the planar CFD. */
	@Test
	void transonicBandErrorPerReferenceIsLocked() {
		double[] bandRange = stats(rangeErrors(false, true));
		assertEquals(9, (int) bandRange[2], "range points in the band");
		assertTrue(bandRange[0] <= BAND_RANGE_MAPE_GATE, "band MAPE against range " + bandRange[0]);
		double[] bandPlanar = stats(planarErrors(BAND_LOW_MACH, BAND_HIGH_MACH));
		assertEquals(2, (int) bandPlanar[2], "planar CFD points in the band");
		assertTrue(bandPlanar[1] <= BAND_PLANAR_MAX_ERROR_GATE, "band max error against planar CFD " + bandPlanar[1]);
	}

	/**
	 * The references themselves (no model): near M 1.08 the planar CFD is far above the range data
	 * and the coning CFD matches them; from M 1.8 up the planar CFD and the range groups agree
	 * within the shots' scatter.
	 */
	@Test
	void referencesDisagreeOnlyInTheTransonicBand() {
		RangePoint group1 = null;
		List<Double> supersonic = new ArrayList<>();
		for (RangePoint p : range) {
			if (!"IX".equals(p.table())) {
				continue;
			}
			if (inBand(p.mach())) {
				group1 = p;
			} else if (p.mach() > 1.8) {
				supersonic.add(errPct(interpolateArl(p.mach(), false), p.value()));
			}
		}
		assertTrue(group1 != null, "Table IX group in the band");
		double planarVsRange = errPct(interpolateArl(group1.mach(), false), group1.value());
		double coningVsRange = errPct(interpolateArl(group1.mach(), true), group1.value());
		assertTrue(planarVsRange > 40, "planar CFD vs range at M " + group1.mach() + ": " + planarVsRange);
		assertTrue(Math.abs(coningVsRange) < 3, "coning CFD vs range at M " + group1.mach() + ": " + coningVsRange);
		assertTrue(stats(supersonic)[0] < 15, "planar CFD vs range groups above M 1.8: " + stats(supersonic)[0]);
	}
}
