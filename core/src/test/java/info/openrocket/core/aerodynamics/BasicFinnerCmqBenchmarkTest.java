package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.TestRepo;

/**
 * Benchmark: ORP pitch damping (Cmq + CmAlphaDot) vs ADA636861 Basic Finner
 * free-flight aeroballistic range data.
 * <p>
 * Source: Dupuis, A.D. and Hathaway, W., "Aeroballistic Range Tests of the
 * Basic Finner Reference Projectile at Supersonic Velocities,"
 * DREV-TM-9703, Defence Research Establishment Valcartier, August 1997.
 * DTIC Accession Number: ADA636861.
 * <p>
 * Data digitized from DREV-TM-9703 (DTIC ADA636861), Tables VII, VIII and IX (pages 42-48).
 * CSV: {@code paper/data/csv/ada636861_basic_finner_cmq.csv}.
 * <p>
 * <b>Data type.</b> Free-flight range data give the <b>combined</b> pitch-damping coefficient
 * {@code (Cmq + CmAlphaDot)}; it is compared with ORP's {@code getCmq() + getCmAlphaDot()}:
 * up to M 0.8 the strip sum with the heuristic Cm_alpha-dot = 0.4 Cmq, from M 1.1 supersonic
 * linear theory (fin chord-scale pitch-rate and lift-lag terms, {@code SupersonicFinDamping};
 * the cylinder's slender-body apparent mass), blended over M 0.8-1.1
 * ({@code AblationConfig.linearTheoryPitchDamping}).
 * <p>
 * <b>Moment reference point.</b> ADA636861 Table I reports CG at 16.50 cm
 * from nose = 5.500 calibres (d = 30 mm). This test explicitly sets
 * {@code FlightConditions.pitchCenter} to that position so the ORP Cmq is
 * computed about the same reference as the experiment.
 * <p>
 * <b>Yaw level.</b> The reductions fitted a linear Cmq (Cmq2 held at zero, Table IX) to motions
 * of mean squared yaw DBSQ (deg^2, the CSV's dbsq column; 0-7 deg rms). The model is evaluated
 * at the yaw sqrt(DBSQ) of each shot or group (Murphy's quasi-linear theory, BRL Report 1216); the
 * zero-yaw value is printed alongside and differs by under 2 % except at the 10 deg^2 groups.
 *
 * <h2>Measured (2026-10-15)</h2>
 * MAPE over the 47 quality-filtered points: <b>20.1 %</b> at the range yaw (19.7 % at zero yaw);
 * it was 34.3 % with the strip sum and Cm_alpha-dot = 0.4 Cmq at every Mach, and 69.1 % with the
 * former transonic Gaussian. Table IX groups: +66 % (M 1.08), +18 % (1.29), +0.6 (1.83), +0.3
 * (2.38), -17.5 (2.72), -4.7 (3.15), -7.2 (3.73), -17 % (4.30).
 * <ul>
 *   <li><b>M 1.05-1.25</b> remains +38 to +87 % above the range data. There the range data are
 *       below every linear result: the planar-pitching CFD of Bhagwandin &amp; Sahu (ARL-TR-6725)
 *       gives -478 at M 1.08 and -454 at M 1.11 against the range's -322 and -289 to -320, and only
 *       their lunar-coning computation (-319 at M 1.08) reproduces the range level; the authors
 *       call the transonic free-flight data uncertain, with another source at -600 near
 *       M 1.1. The model is 10-19 % above the planar CFD there.</li>
 *   <li><b>Supersonic</b> M 1.8-4.5: within -36 to +27 % per shot, the scatter of the shots.</li>
 * </ul>
 * {@link BasicFinnerPitchDampingReferencesTest} sets these results beside the planar-pitching CFD
 * per Mach, with a separate error per reference.
 */
@Tag("slow")  // heavy Cmq benchmark (~13 s); excluded by default, run with -Pslow
public class BasicFinnerCmqBenchmarkTest {

	/**
	 * Regression guard: 21 %, just above the measured 20.1 % (2026-10-15, supersonic linear-theory
	 * damping), the same gate as {@link BasicFinnerPitchDampingReferencesTest}. It was 25 %, 40 %
	 * against 34.3 % with the strip sum and Cm_alpha-dot = 0.4 Cmq, and 75 % against the 69.1 % of
	 * 2026-04-17.
	 */
	private static final double MAPE_GATE_PCT = 21.0;

	/** ADA636861 Table I: CG at 16.50 cm from nose (5.500 cal, d = 30 mm). */
	private static final double CG_FROM_NOSE_M = 0.1650;

	private static final String CSV_PATH = "paper/data/csv/ada636861_basic_finner_cmq.csv";

	@BeforeAll
	static void setup() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		Injector injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	// ------------------------------------------------------------------
	// CSV parsing
	// ------------------------------------------------------------------

	private static final class Point {
		final String shot;
		final double mach;
		final double cmqExp;
		final String sourceTable;
		final String qualityFlag;
		/** Mean squared yaw of the shot or group, deg^2 (ADA636861 column DBSQ). */
		final double dbsq;

		Point(String shot, double mach, double cmqExp, String sourceTable, double dbsq, String qualityFlag) {
			this.shot = shot;
			this.mach = mach;
			this.cmqExp = cmqExp;
			this.sourceTable = sourceTable;
			this.dbsq = dbsq;
			this.qualityFlag = qualityFlag;
		}
	}

	private static List<Point> loadDigitizedPoints() throws IOException {
		Path path = TestRepo.require(CSV_PATH).toPath();

		List<Point> out = new ArrayList<>();
		try (BufferedReader r = Files.newBufferedReader(path, StandardCharsets.UTF_8)) {
			String line;
			boolean headerSeen = false;
			while ((line = r.readLine()) != null) {
				String trimmed = line.trim();
				if (trimmed.isEmpty() || trimmed.startsWith("#")) continue;
				if (!headerSeen) {
					// First non-comment line is the header row "shot,mach,cmq,..."
					headerSeen = true;
					continue;
				}
				String[] f = trimmed.split(",");
				// Columns (per CSV header):
				//   shot, mach, cmq, source_table, dbsq, probable_error_pct, quality_flag
				if (f.length < 7) continue;
				String shot = f[0];
				double mach = Double.parseDouble(f[1]);
				double cmq = Double.parseDouble(f[2]);
				String table = f[3];
				double dbsq = Double.parseDouble(f[4]);
				String quality = f[6];
				out.add(new Point(shot, mach, cmq, table, dbsq, quality));
			}
		}
		assertFalse(out.isEmpty(), "No digitized Cmq rows parsed from CSV");
		return out;
	}

	// ------------------------------------------------------------------
	// ORP Cmq at fixed Mach, with pitch centre at ADA636861 CG
	// ------------------------------------------------------------------

	/** Returns {ORP_cmq, ORP_cmAlphaDot, ORP_combined (= cmq + cmAlphaDot)} at zero yaw. */
	private double[] orpDampingCoefficients(double mach) {
		return orpDampingCoefficients(mach, 0.0);
	}

	/**
	 * Returns {ORP_cmq, ORP_cmAlphaDot, ORP_combined} at the given total angle of attack. The
	 * range reductions fitted a linear Cmq (Cmq2 held at zero, ADA636861 Table IX) to motions of
	 * mean squared yaw DBSQ, so by quasi-linear theory (Murphy, BRL Report 1216) the comparable
	 * model value is the one at the yaw level sqrt(DBSQ): the strip sum then uses the secant
	 * normal-force slopes of the components there (as StaticMarginValidationTest does for CNa).
	 */
	private double[] orpDampingCoefficients(double mach, double aoaDeg) {
		Rocket rocket = SupersonicTestRockets.makeBasicFinner();
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(mach);
		conditions.setAOA(Math.toRadians(aoaDeg));
		// CG reference: ADA636861 Table I, 16.50 cm from nose.
		conditions.setPitchCenter(new Coordinate(CG_FROM_NOSE_M, 0.0, 0.0, 0.0));
		// A non-zero pitch rate is required for calculateDampingMoments to produce
		// a finite pitch-damping moment; it does not alter the derivative itself.
		conditions.setPitchRate(0.05);
		AerodynamicForces forces = calc.getAerodynamicForces(config, conditions, new WarningSet());
		double cmq = forces.getCmq();
		double cmAlphaDot = forces.getCmAlphaDot();
		return new double[] { cmq, cmAlphaDot, cmq + cmAlphaDot };
	}

	// ------------------------------------------------------------------
	// Main MAPE gate test + per-point CSV export
	// ------------------------------------------------------------------

	@Test
	void testMapeVsAda636861() throws IOException {
		List<Point> points = loadDigitizedPoints();

		// Build the per-point comparison table.
		StringBuilder table = new StringBuilder();
		table.append("=== ADA636861 Basic Finner Cmq benchmark ===\n");
		table.append(String.format(
				"CG reference: %.4f m from nose (%.3f cal)%n",
				CG_FROM_NOSE_M, CG_FROM_NOSE_M / 0.030));
		table.append("ORP combined = Cmq + CmAlphaDot at the shot's rms yaw sqrt(DBSQ); comb_0 at zero yaw\n\n");
		table.append(String.format(Locale.US,
				"%-12s %-8s %-5s %-6s %-10s %-10s %-10s %-10s %-10s %-10s%n",
				"shot", "mach", "tbl", "yaw", "cmq_exp", "cmq_orp", "cmadot_orp",
				"comb_orp", "err_%", "err0_%"));

		List<String[]> csvRows = new ArrayList<>();
		csvRows.add(new String[] { "shot", "mach", "source_table", "quality_flag",
				"cmq_exp_combined", "cmq_orp", "cmadot_orp", "combined_orp",
				"err_pct", "abs_err_pct", "included_in_mape" });

		double sumAbsPct = 0.0;
		double sumAbsPct0 = 0.0;
		int included = 0;
		double worstAbs = 0.0;
		String worstShot = "";
		double worstMach = Double.NaN;
		double worstErr = 0.0;

		// Cache ORP Cmq per unique Mach to keep run time bounded.
		java.util.Map<Double, double[]> cache = new java.util.LinkedHashMap<>();

		for (Point p : points) {
			double[] orp0 = cache.computeIfAbsent(p.mach, this::orpDampingCoefficients);
			double yawDeg = Math.sqrt(p.dbsq);
			double[] orp = orpDampingCoefficients(p.mach, yawDeg);
			double combined = orp[2];
			double errPct = (combined - p.cmqExp) / p.cmqExp * 100.0;
			double errPct0 = (orp0[2] - p.cmqExp) / p.cmqExp * 100.0;

			boolean includeInMape = "ok".equalsIgnoreCase(p.qualityFlag);
			if (includeInMape) {
				sumAbsPct += Math.abs(errPct);
				sumAbsPct0 += Math.abs(errPct0);
				included++;
				if (Math.abs(errPct) > worstAbs) {
					worstAbs = Math.abs(errPct);
					worstShot = p.shot;
					worstMach = p.mach;
					worstErr = errPct;
				}
			}

			table.append(String.format(Locale.US,
					"%-12s %-8.3f %-5s %-6.2f %-10.2f %-10.2f %-10.2f %-10.2f %+-9.1f %+-9.1f%s%n",
					p.shot, p.mach, p.sourceTable, yawDeg, p.cmqExp,
					orp[0], orp[1], orp[2], errPct, errPct0,
					includeInMape ? "" : " (" + p.qualityFlag + ")"));

			csvRows.add(new String[] {
					p.shot,
					String.format(Locale.US, "%.4f", p.mach),
					p.sourceTable,
					p.qualityFlag,
					String.format(Locale.US, "%.4f", p.cmqExp),
					String.format(Locale.US, "%.4f", orp[0]),
					String.format(Locale.US, "%.4f", orp[1]),
					String.format(Locale.US, "%.4f", orp[2]),
					String.format(Locale.US, "%.3f", errPct),
					String.format(Locale.US, "%.3f", Math.abs(errPct)),
					Boolean.toString(includeInMape)
			});
		}

		assertTrue(included > 0, "No quality_flag=ok rows available for MAPE");
		double mape = sumAbsPct / included;
		double mape0 = sumAbsPct0 / included;

		table.append(String.format(Locale.US,
				"%nQuality-filtered points (flag=ok) : %d of %d%n", included, points.size()));
		table.append(String.format(Locale.US, "MAPE (|combined_ORP - Cmq_exp| / |Cmq_exp|) : %.1f %%"
				+ " at the range yaw, %.1f %% at zero yaw%n", mape, mape0));
		table.append(String.format(Locale.US, "Worst point : shot=%s M=%.3f err=%+.1f %%%n",
				worstShot, worstMach, worstErr));
		table.append(String.format(Locale.US, "Gate        : %.0f %%%n", MAPE_GATE_PCT));

		TestLog.println(table);

		// Write per-point CSV artifact for audit.
		Path reportDir = TestRepo.reportDir("basic-finner-cmq").toPath();
		Path reportCsv = reportDir.resolve("basic_finner_cmq_vs_ada636861.csv");
		try (BufferedWriter w = Files.newBufferedWriter(reportCsv, StandardCharsets.UTF_8)) {
			w.write("# ORP vs ADA636861 Basic Finner Cmq benchmark\n");
			w.write(String.format(Locale.US,
					"# CG reference: %.4f m from nose (%.3f cal)%n",
					CG_FROM_NOSE_M, CG_FROM_NOSE_M / 0.030));
			w.write("# combined_orp = ORP getCmq() + ORP getCmAlphaDot()\n");
			w.write("# err_pct = (combined_orp - cmq_exp_combined) / cmq_exp_combined * 100\n");
			w.write(String.format(Locale.US, "# MAPE (flag=ok only): %.1f %%%n", mape));
			for (String[] row : csvRows) {
				w.write(String.join(",", row));
				w.newLine();
			}
		}
		TestLog.println("Report written to: " + reportCsv.toAbsolutePath());

		// Per project rules, do NOT tune the gate to pass. If ORP disagrees
		// badly, the test fails and the disagreement is reported in the CSV
		// artifact and stdout above.
		assertTrue(mape <= MAPE_GATE_PCT,
				String.format(Locale.US,
						"Basic Finner Cmq MAPE %.1f%% exceeds gate %.0f%% "
								+ "(worst %s M=%.3f err=%+.1f%%). "
								+ "See build/reports/basic-finner-cmq/ for full table.",
						mape, MAPE_GATE_PCT, worstShot, worstMach, worstErr));
	}

	// ------------------------------------------------------------------
	// Sign + sanity trend tests (these should never require tuning).
	// ------------------------------------------------------------------

	/** Cmq must be stabilizing (negative) at all Mach numbers tested. */
	@Test
	void testCmqSignIsStabilizing() {
		double[] machPoints = { 1.077, 1.293, 1.832, 2.375, 2.718, 3.147, 3.734, 4.300 };
		for (double m : machPoints) {
			double[] orp = orpDampingCoefficients(m);
			assertTrue(orp[0] < 0, "Cmq should be negative (stabilizing) at M=" + m
					+ ", got " + orp[0]);
			assertTrue(orp[2] < 0,
					"Combined damping should be negative at M=" + m + ", got " + orp[2]);
		}
	}

	/**
	 * At each multi-fit Mach point from ADA636861 Table IX, ORP damping must
	 * stay inside a loose order-of-magnitude envelope of the experiment. The
	 * envelope bounds are chosen to catch gross regressions (sign flip,
	 * decade drift, unit scaling errors) while tolerating the current known
	 * biases documented in the class Javadoc:
	 * <ul>
	 *   <li>Transonic (M&lt;=1.1): ORP overpredicts by up to 1.9x (see the class
	 *       Javadoc; not a fin CNa excess).</li>
	 *   <li>Supersonic: within -36 to +27 %.</li>
	 * </ul>
	 * The envelope {@code 0.5 < ratio < 3.0} admits both biases while still
	 * asserting the sign is correct; a reintroduced transonic augmentation
	 * (4-6x) fails it.
	 */
	@Test
	void testEnvelopeVsMultiFit() throws IOException {
		List<Point> points = loadDigitizedPoints();
		int checked = 0;
		for (Point p : points) {
			if (!"IX".equals(p.sourceTable)) continue;
			double[] orp = orpDampingCoefficients(p.mach);
			double combined = orp[2];
			double ratio = combined / p.cmqExp;
			assertTrue(ratio > 0.0,
					"ORP damping sign differs from experiment at M=" + p.mach
							+ " (orp=" + combined + " exp=" + p.cmqExp + ")");
			assertTrue(ratio > 0.5 && ratio < 3.0,
					String.format(Locale.US,
							"ORP/exp ratio out of 0.5..3.0 envelope at M=%.3f: "
									+ "orp=%.2f exp=%.2f ratio=%.2f",
							p.mach, combined, p.cmqExp, ratio));
			checked++;
		}
		assertTrue(checked >= 5, "Expected >=5 Table IX multi-fit points, got " + checked);
	}
}
