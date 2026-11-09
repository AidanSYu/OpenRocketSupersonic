package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.CoordinateIF;
import info.openrocket.core.util.TestLog;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceLock;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;

import java.io.StringWriter;
import java.util.List;
import java.util.Map;

/**
 * Regression test suite for aerodynamic coefficients across the full Mach range.
 * <p>
 * These tests capture the current OpenRocket outputs as baselines. When supersonic
 * models are upgraded, the baselines should be updated to reflect the new (better)
 * values. Until then, they guard against unintentional regressions.
 * <p>
 * Tolerance is intentionally loose (5-10%) to allow minor refactoring without
 * breaking tests, while still catching major regressions.
 * <p>
 * ResourceLock: testDCdDMachBounded is a 7-minute CPU hog (1175 aero calculations).
 * Acquiring "AERO_CPU_HEAVY" prevents it from running concurrently with SimVRealBenchmarkTest's
 * long-running flight simulations, which would cause the simulations to time out.
 */
@ResourceLock("AERO_CPU_HEAVY")
@Tag("slow")  // heavy supersonic baseline validation (~1.3 min); excluded by default, run with -Pslow
public class SupersonicBaselineTest {

	/** Regression lock on the drag snapshot (re-captured 2026-11); was 10%, which let the values drift unseen. */
	private static final double TOLERANCE_CD = 1e-4;
	private static final double TOLERANCE_CNA = 0.10;   // 10% relative tolerance for CNa
	private static final double TOLERANCE_CP = 0.005;    // 5mm absolute tolerance for CP position
	private static final double AOA_RAD = Math.toRadians(2.0); // 2 degree AoA for stability tests

	private static Injector injector;

	@BeforeAll
	public static void setup() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	// ==================== Cone-Cylinder Baselines ====================

	/**
	 * Total CD vs Mach for cone-cylinder (no fins).
	 * Baseline values captured from current OpenRocket Barrowman calculator.
	 * These will be replaced with RASAero/analytical targets as phases complete.
	 */
	@ParameterizedTest(name = "Cone-Cylinder CD at M{0}")
	@CsvSource({
			"0.3,  0.420529", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.412511)
			"0.5,  0.437229", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.429127)
			"0.9,  0.546484", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.539050)
			"1.1,  0.693648", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.686979)
			"1.5,  0.444070", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.438275)
			"2.0,  0.358097", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.353350)
			"3.0,  0.264919", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.262312)
			"5.0,  0.174942", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.176455)
	})
	public void testConeCylinderCd(double mach, double expectedCD) {
		double cd = computeTotalCD(SupersonicTestRockets.makeConeCylinder(), mach);
		assertRelativeEquals("Cone-Cylinder CD at M" + mach, expectedCD, cd, TOLERANCE_CD);
	}

	@ParameterizedTest(name = "Ogive-Cylinder CD at M{0}")
	@CsvSource({
			"0.3,  0.409032", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.400712)
			"0.5,  0.425355", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.417169)
			"0.9,  0.481083", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.473367)
			"1.1,  0.551797", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.544110)
			"1.5,  0.453259", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.447245)
			"2.0,  0.381556", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.378160)
			"3.0,  0.280634", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.277929)
			"5.0,  0.180707", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.191877)
	})
	public void testOgiveCylinderCd(double mach, double expectedCD) {
		double cd = computeTotalCD(SupersonicTestRockets.makeOgiveCylinder(), mach);
		assertRelativeEquals("Ogive-Cylinder CD at M" + mach, expectedCD, cd, TOLERANCE_CD);
	}

	// Every row was re-captured in the pre-release review: rows that had moved by more than
	// 1 % (CP: 1 mm) since their capture carry "pre-release review re-capture" and their old
	// value. They moved with the release fixes as a whole (B1/S1 body lift and recompression,
	// B2 nose drag, D3 boattail base drag, D11 boundary-layer base factor, F2/F10 fin drag),
	// so the 10 % band is centred on current behaviour again. Unmarked rows are within 1 %.
	//
	// Transonic/supersonic fin-bearing CD locks re-baselined 2026-06-02 to the
	// current production model: the fin wave-drag / finned-base path strengthened
	// by ~12-18% in M0.9-3.0 since these snapshots were first captured. The current
	// fin drag is externally anchored by Basic Finner (ADA636861, 11.9% MAPE),
	// NACA TN 3650, and the 28-flight corpus; these remain internal 10%-tolerance
	// regression locks, not external truth.
	@ParameterizedTest(name = "Cone-Cylinder-Fins CD at M{0}")
	@CsvSource({
			"0.3,  0.704140", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.652347)
			"0.5,  0.727010", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.691951)
			"0.9,  0.863132", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.889115)
			"1.1,  1.061912", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 1.098729)
			"1.5,  0.897969", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.829207)
			"2.0,  0.782819", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.733411)
			"3.0,  0.655261", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.632566)
			"5.0,  0.498347", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.523796)
	})
	public void testConeCylinderFinsCd(double mach, double expectedCD) {
		double cd = computeTotalCD(SupersonicTestRockets.makeConeCylinderFins(), mach);
		assertRelativeEquals("Cone-Cylinder-Fins CD at M" + mach, expectedCD, cd, TOLERANCE_CD);
	}

	@ParameterizedTest(name = "Ogive-Boattail-Fins CD at M{0}")
	@CsvSource({
			"0.3,  0.583179", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.528638)
			"0.5,  0.591081", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.545167)
			"0.9,  0.623603", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.605786)
			// Afterbody wave drag (2026-10): the 6.7 deg conical boattail (fineness 4.3, attached flow) carries the
			// wave drag of linearized theory (AfterbodyWaveDrag; DATCOM Fig. 4.2.3.1-28), 0.05-0.09.
			"1.1,  0.813627", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.837990)
			"1.5,  0.802386", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.802935)
			"2.0,  0.720780", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.724099)
			"3.0,  0.590043", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.553113)
			"5.0,  0.477806", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.471166)
	})
	public void testOgiveBoattailFinsCd(double mach, double expectedCD) {
		double cd = computeTotalCD(SupersonicTestRockets.makeOgiveBoattailFins(), mach);
		assertRelativeEquals("Ogive-Boattail-Fins CD at M" + mach, expectedCD, cd, TOLERANCE_CD);
	}

	@ParameterizedTest(name = "VonKarman-Fins CD at M{0}")
	@CsvSource({
			"0.3,  0.462287", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.432102)
			"0.5,  0.491619", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.470366)
			"0.9,  0.692340", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.701826)
			"1.1,  0.793737", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.850167)
			"1.5,  0.719384", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.713917)
			"2.0,  0.615427", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.607128)
			"3.0,  0.506785", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.502625)
			"5.0,  0.371942", // re-captured 2026-11 at 0.01% (corpus-sized constants off; earlier drift hidden by the old 10% tolerance) (was 0.399909)
	})
	public void testVonKarmanFinsCd(double mach, double expectedCD) {
		double cd = computeTotalCD(SupersonicTestRockets.makeVonKarmanFins(), mach);
		assertRelativeEquals("VonKarman-Fins CD at M" + mach, expectedCD, cd, TOLERANCE_CD);
	}

	// ==================== Stability Baselines ====================

	// CNa here is CN / alpha at alpha = 2 deg, so it includes the body crossflow lift. B1
	// restored it at every Mach (Galejs K = 1.1 subsonically as upstream, Jorgensen
	// eta Cd_c supersonically); the fork had set it to zero from M 1.3. S1 also lets the fins
	// see the recompressed free stream instead of the over-expanded shoulder flow, which
	// raises their supersonic CNa. Rows re-baselined for those two fixes are marked, as are
	// rows re-captured in the pre-release review; unmarked rows are within 1 % of current.
	@ParameterizedTest(name = "Cone-Cylinder-Fins CNa at M{0}")
	@CsvSource({
			"0.3,  8.471678",
			// The M 1.0 and 1.5 rows include the known transonic fin-lift hump (SUPERSONIC_MODELING.md
			// 9b-9d): CNa above the M 0.3 value is not validated physics, and a fix of the hump
			// will move them
			"1.0,  11.071041", // P3 two-face 4/beta fin lift, transonic end (was 9.414960); known residual
			"1.5,  11.379165", // P1/P3 4/beta fin lift + NACA 1307 interference (was 6.414273); known residual
			"2.0,  8.658276", // P1/P3 4/beta fin lift + NACA 1307 interference (was 5.008001)
			"3.0,  6.822227", // P1/P3 4/beta fin lift + NACA 1307 interference (was 4.053841)
			"5.0,  5.541006", // P1/P3 4/beta fin lift + NACA 1307 interference (was 3.421468)
	})
	public void testConeCylinderFinsCNa(double mach, double expectedCNa) {
		double cna = computeTotalCNa(SupersonicTestRockets.makeConeCylinderFins(), mach);
		assertRelativeEquals("Cone-Cylinder-Fins CNa at M" + mach, expectedCNa, cna, TOLERANCE_CNA);
	}

	// CP baselines: rows marked B1/S1 were re-baselined for the restored body crossflow lift and
	// the shoulder recompression seen by the fins (the fork had zero body lift from M 1.3).
	// With PNK removed supersonically, fin interference uses the simpler (1+tau) factor
	// (matching RASAero II), so fin CNa is higher and CP sits more aft.  The boattail's
	// negative Barrowman lift is zeroed supersonically (Fix 2); at low M it partially
	// cancels fin lift, placing CP relatively forward.
	// The Ogive-Boattail-Fins geometry remains numerically sensitive at high Mach because
	// fin lift and boattail negative lift nearly cancel — use testCpPositionSanity (5cm
	// margin) rather than this test for out-of-tolerance diagnostics.
	@ParameterizedTest(name = "Ogive-Boattail-Fins CP at M{0}")
	@CsvSource({
			"0.3,  0.443436",
			"1.0,  0.508093", // transonic CNa bridge anchored at (M^2-1)/(t/c)^(2/3) = 2, transonic lift anchor: higher fin lift at M 1 (was 0.500060)
			"1.5,  0.494181", // finite-panel fin lift, 2026-10 (was 0.505183)
			"2.0,  0.445288", // finite-panel fin lift, 2026-10 (was 0.453116)
			"3.0,  0.385955", // revised fin lift, carry-over and nose-cylinder lift (was 0.320292)
			"5.0,  0.335552", // revised fin lift, carry-over and nose-cylinder lift (was 0.263184)
	})
	public void testOgiveBoattailFinsCPx(double mach, double expectedCPx) {
		double cpx = computeTotalCPx(SupersonicTestRockets.makeOgiveBoattailFins(), mach);
		assertEquals(expectedCPx, cpx, TOLERANCE_CP,
				String.format("Ogive-Boattail-Fins CP at M%.1f", mach));
	}

	// ==================== Sanity Checks ====================

	/**
	 * Verify that CD is non-negative at all Mach numbers.
	 */
	@Test
	public void testCdNonNegativeAllGeometries() {
		Rocket[] rockets = {
			SupersonicTestRockets.makeConeCylinder(),
			SupersonicTestRockets.makeOgiveCylinder(),
			SupersonicTestRockets.makeConeCylinderFins(),
			SupersonicTestRockets.makeOgiveBoattailFins(),
			SupersonicTestRockets.makeVonKarmanFins(),
		};
		double[] machs = { 0.3, 0.5, 0.8, 0.9, 0.95, 1.0, 1.05, 1.1, 1.5, 2.0, 3.0, 5.0 };

		for (Rocket rocket : rockets) {
			for (double mach : machs) {
				double cd = computeTotalCD(rocket, mach);
				assertTrue(cd >= 0,
						String.format("%s has negative CD (%.6f) at M%.2f", rocket.getName(), cd, mach));
				assertFalse(Double.isNaN(cd),
						String.format("%s has NaN CD at M%.2f", rocket.getName(), mach));
				assertFalse(Double.isInfinite(cd),
						String.format("%s has infinite CD at M%.2f", rocket.getName(), mach));
			}
		}
	}

	/**
	 * Verify CD increases through the transonic regime (drag rise).
	 * CD at M=1.1 should be greater than CD at M=0.5 for all geometries.
	 */
	@Test
	public void testTransonicDragRise() {
		Rocket[] rockets = {
			SupersonicTestRockets.makeConeCylinder(),
			SupersonicTestRockets.makeOgiveCylinder(),
			SupersonicTestRockets.makeConeCylinderFins(),
			SupersonicTestRockets.makeOgiveBoattailFins(),
			SupersonicTestRockets.makeVonKarmanFins(),
		};

		for (Rocket rocket : rockets) {
			double cdSubsonic = computeTotalCD(rocket, 0.5);
			double cdTransonic = computeTotalCD(rocket, 1.1);
			assertTrue(cdTransonic > cdSubsonic,
					String.format("%s: CD at M1.1 (%.6f) should exceed CD at M0.5 (%.6f)",
							rocket.getName(), cdTransonic, cdSubsonic));
		}
	}

	/**
	 * Verify that CP is approximately aft of nose tip for finned rockets.
	 * <p>
	 * The Ogive-Boattail-Fins geometry at high Mach (≥3) is a known model edge case:
	 * the boattail's negative slender-body Barrowman lift nearly cancels the positive
	 * nose+fin lift (fins reduced by Ackeret K1 = 2/√(M²−1)), making the total CN very
	 * small and the CP location numerically ill-conditioned.  We allow a 5cm forward
	 * margin to accommodate this edge case while still flagging clearly broken values.
	 */
	@Test
	public void testCpPositionSanity() {
		Rocket[] rockets = {
			SupersonicTestRockets.makeConeCylinderFins(),
			SupersonicTestRockets.makeOgiveBoattailFins(),
			SupersonicTestRockets.makeVonKarmanFins(),
		};
		double[] machs = { 0.3, 1.0, 1.5, 2.0, 3.0, 5.0 };
		final double NOSE_TIP_MARGIN = -0.05; // 5cm forward margin for boattail high-Mach edge case

		for (Rocket rocket : rockets) {
			for (double mach : machs) {
				double cpx = computeTotalCPx(rocket, mach);
				assertTrue(cpx > NOSE_TIP_MARGIN,
						String.format("%s: CP (%.4f) more than 5cm forward of nose tip at M%.1f",
								rocket.getName(), cpx, mach));
				assertFalse(Double.isNaN(cpx),
						String.format("%s has NaN CP at M%.1f", rocket.getName(), mach));
			}
		}
	}

	/**
	 * Verify that ogive produces less wave drag than cone at supersonic speeds
	 * (for the same fineness ratio / dimensions).
	 * Compares total CD with a small tolerance to account for the slightly larger
	 * ogive wetted area which adds friction drag.
	 */
	@Test
	public void testOgiveLessDragThanCone() {
		double[] supersonicMachs = { 1.5, 2.0, 3.0 };

		for (double mach : supersonicMachs) {
			double coneCd = computeTotalCD(SupersonicTestRockets.makeConeCylinder(), mach);
			double ogiveCd = computeTotalCD(SupersonicTestRockets.makeOgiveCylinder(), mach);
			double tolerance = 0.03; // ogive wave drag now uses geometric sinphi (not forced 0)
			assertTrue(ogiveCd <= coneCd + tolerance,
					String.format("Ogive CD (%.6f) should be <= Cone CD (%.6f) + %.3f at M%.1f",
							ogiveCd, coneCd, tolerance, mach));
		}
	}

	/**
	 * Verify CD is smooth through the transonic region — no huge jumps
	 * between adjacent Mach points.
	 */
	@Test
	public void testTransonicSmoothness() {
		Rocket rocket = SupersonicTestRockets.makeConeCylinderFins();
		double[] machs = { 0.8, 0.85, 0.9, 0.95, 1.0, 1.05, 1.1, 1.15, 1.2, 1.3, 1.5 };

		double prevCd = computeTotalCD(rocket, machs[0]);
		for (int i = 1; i < machs.length; i++) {
			double cd = computeTotalCD(rocket, machs[i]);
			double jump = Math.abs(cd - prevCd);
			// Allow up to 100% change between adjacent 0.05 Mach steps in transonic,
			// but flag truly discontinuous jumps
			assertTrue(jump < prevCd * 2.0 + 0.1,
					String.format("CD jump too large between M%.2f (%.6f) and M%.2f (%.6f), delta=%.6f",
							machs[i - 1], prevCd, machs[i], cd, jump));
			prevCd = cd;
		}
	}

	/**
	 * CSV export smoke test — verify we can generate output without errors.
	 */
	@Test
	public void testCsvExportRuns() throws Exception {
		Rocket rocket = SupersonicTestRockets.makeConeCylinderFins();
		List<AeroCoeffientExporter.ComponentAeroData> data =
				AeroCoeffientExporter.machSweep(rocket, 0.3, 5.0, 0.5, AOA_RAD);

		assertFalse(data.isEmpty(), "Mach sweep produced no data");

		StringWriter writer = new StringWriter();
		AeroCoeffientExporter.writeCsv(data, writer);
		String csv = writer.toString();

		assertTrue(csv.contains("Mach,"), "CSV should have header");
		assertTrue(csv.contains("Conical Nose"), "CSV should contain nose cone data");
		assertTrue(csv.contains("4 Fin Set"), "CSV should contain fin data");

		// Print to console for manual inspection during development
		TestLog.println("\n=== Cone-Cylinder-Fins Mach Sweep (totals) ===");
		TestLog.println("Mach     FrictionCD  PressureCD  BaseCD    TotalCD   CNa       CP_x");
		for (AeroCoeffientExporter.ComponentAeroData d : AeroCoeffientExporter.filterTotalOnly(data)) {
			TestLog.printf("%.1f      %.6f  %.6f  %.6f  %.6f  %.6f  %.6f%n",
					d.mach, d.frictionCD, d.pressureCD, d.baseCD, d.totalCD, d.cna, d.cpX);
		}
	}

	// ==================== Phase 2 Validation Gate ====================

	/**
	 * Validation gate: no Cd discontinuities across regime transitions.
	 * <p>
	 * Verify that dCd/dM is bounded everywhere from M 0.3-5.0.
	 * A bounded derivative means no discontinuous jumps at transonic boundaries.
	 * The maximum allowable |dCd/dM| is set generously (5.0) to allow the
	 * steep transonic drag rise while catching true discontinuities.
	 * <p>
	 * Split into per-rocket tests so JUnit 5 can execute them in parallel.
	 */
	@Test
	public void testDCdDMachBounded_ConeCylinder() {
		assertDCdDMachBounded(SupersonicTestRockets.makeConeCylinder());
	}

	@Test
	public void testDCdDMachBounded_OgiveCylinder() {
		assertDCdDMachBounded(SupersonicTestRockets.makeOgiveCylinder());
	}

	@Test
	public void testDCdDMachBounded_ConeCylinderFins() {
		assertDCdDMachBounded(SupersonicTestRockets.makeConeCylinderFins());
	}

	@Test
	public void testDCdDMachBounded_OgiveBoattailFins() {
		assertDCdDMachBounded(SupersonicTestRockets.makeOgiveBoattailFins());
	}

	@Test
	public void testDCdDMachBounded_VonKarmanFins() {
		assertDCdDMachBounded(SupersonicTestRockets.makeVonKarmanFins());
	}

	private void assertDCdDMachBounded(Rocket rocket) {
		double step = 0.02;
		double maxAllowedSlope = 5.0; // max |dCd/dM| per unit Mach

		double prevCd = computeTotalCD(rocket, 0.3);
		for (double m = 0.3 + step; m <= 5.0 + 0.001; m += step) {
			double cd = computeTotalCD(rocket, m);
			double slope = Math.abs(cd - prevCd) / step;
			assertTrue(slope < maxAllowedSlope,
					String.format("%s: |dCd/dM| = %.2f at M=%.2f exceeds limit %.1f (Cd went %.6f -> %.6f)",
							rocket.getName(), slope, m, maxAllowedSlope, prevCd, cd));
			prevCd = cd;
		}
	}

	/**
	 * Validation gate: Cd should decrease after the transonic peak.
	 * For all geometries, Cd at M=3.0 should be less than Cd at M=1.1.
	 */
	@Test
	public void testSupersonicCdDecay() {
		Rocket[] rockets = {
			SupersonicTestRockets.makeConeCylinder(),
			SupersonicTestRockets.makeOgiveCylinder(),
			SupersonicTestRockets.makeConeCylinderFins(),
			SupersonicTestRockets.makeOgiveBoattailFins(),
			SupersonicTestRockets.makeVonKarmanFins(),
		};

		for (Rocket rocket : rockets) {
			double cdPeak = computeTotalCD(rocket, 1.1);
			double cdM3 = computeTotalCD(rocket, 3.0);
			assertTrue(cdM3 < cdPeak,
					String.format("%s: Cd at M3 (%.6f) should be < Cd at M1.1 (%.6f)",
							rocket.getName(), cdM3, cdPeak));
		}
	}

	/**
	 * Validation gate: ogive produces less wave drag than cone at same dimensions.
	 * At very high Mach (M5), the ogive's larger wetted area adds friction drag
	 * that can offset its wave drag advantage, so use a generous tolerance.
	 */
	@Test
	public void testOgiveLessDragThanConeHighMach() {
		double cdCone = computeTotalCD(SupersonicTestRockets.makeConeCylinder(), 5.0);
		double cdOgive = computeTotalCD(SupersonicTestRockets.makeOgiveCylinder(), 5.0);
		assertTrue(cdOgive <= cdCone + 0.02,
				String.format("Ogive CD (%.6f) should be <= Cone CD (%.6f) + 0.02 at M5", cdOgive, cdCone));
	}

	// ==================== Baseline Capture Utility ====================

	/**
	 * Not a test — utility to capture current baselines for all geometries.
	 * Run this manually to generate baseline values for the parameterized tests above.
	 */
	@Test
	@Tag("diagnostic")
	public void captureBaselines() {
		TestLog.println("\n============================================");
		TestLog.println("  BASELINE CAPTURE — Current OpenRocket Output");
		TestLog.println("============================================\n");

		captureRocketBaseline("Cone-Cylinder", SupersonicTestRockets.makeConeCylinder());
		captureRocketBaseline("Ogive-Cylinder", SupersonicTestRockets.makeOgiveCylinder());
		captureRocketBaseline("Cone-Cylinder-Fins", SupersonicTestRockets.makeConeCylinderFins());
		captureRocketBaseline("Ogive-Boattail-Fins", SupersonicTestRockets.makeOgiveBoattailFins());
		captureRocketBaseline("VonKarman-Fins", SupersonicTestRockets.makeVonKarmanFins());
	}

	private void captureRocketBaseline(String name, Rocket rocket) {
		double[] machs = { 0.3, 0.5, 0.8, 0.9, 1.0, 1.1, 1.5, 2.0, 3.0, 5.0 };

		TestLog.printf("--- %s ---%n", name);
		TestLog.printf("%-6s  %-10s  %-10s  %-10s  %-10s  %-10s  %-10s%n",
				"Mach", "FrictionCD", "PressureCD", "BaseCD", "TotalCD", "CNa", "CP_x");

		for (double mach : machs) {
			FlightConfiguration config = rocket.getSelectedConfiguration();
			BarrowmanCalculator calc = new BarrowmanCalculator();
			FlightConditions conditions = new FlightConditions(config);
			conditions.setMach(mach);
			conditions.setAOA(AOA_RAD);
			WarningSet warnings = new WarningSet();

			AerodynamicForces total = calc.getAerodynamicForces(config, conditions, warnings);
			Map<RocketComponent, AerodynamicForces> forceMap = calc.getForceAnalysis(config, conditions, warnings);
			AerodynamicForces rocketForces = forceMap.get(rocket);

			double frictionCD = rocketForces != null ? nanToZero(rocketForces.getFrictionCD()) : 0;
			double pressureCD = rocketForces != null ? nanToZero(rocketForces.getPressureCD()) : 0;
			double baseCD = rocketForces != null ? nanToZero(rocketForces.getBaseCD()) : 0;
			double totalCD = nanToZero(total.getCD());
			double cna = 0;
			double cpX = 0;
			CoordinateIF cp = total.getCP();
			if (cp != null) {
				cna = cp.getWeight();
				cpX = cp.getX();
			}

			TestLog.printf("%-6.1f  %-10.6f  %-10.6f  %-10.6f  %-10.6f  %-10.6f  %-10.6f%n",
					mach, frictionCD, pressureCD, baseCD, totalCD, cna, cpX);
		}
		TestLog.println();
	}

	// ==================== Helpers ====================

	private double computeTotalCD(Rocket rocket, double mach) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(mach);
		conditions.setAOA(0.0);
		WarningSet warnings = new WarningSet();

		AerodynamicForces forces = calc.getAerodynamicForces(config, conditions, warnings);
		return forces.getCD();
	}

	private double computeTotalCNa(Rocket rocket, double mach) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(mach);
		conditions.setAOA(AOA_RAD);
		WarningSet warnings = new WarningSet();

		CoordinateIF cp = calc.getCP(config, conditions, warnings);
		return cp != null ? cp.getWeight() : 0;
	}

	private double computeTotalCPx(Rocket rocket, double mach) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(mach);
		conditions.setAOA(AOA_RAD);
		WarningSet warnings = new WarningSet();

		CoordinateIF cp = calc.getCP(config, conditions, warnings);
		return cp != null ? cp.getX() : Double.NaN;
	}

	private static void assertRelativeEquals(String message, double expected, double actual, double relativeTolerance) {
		double absTolerance = Math.abs(expected) * relativeTolerance + 1e-6; // add small absolute floor
		assertEquals(expected, actual, absTolerance,
				String.format("%s: expected=%.6f actual=%.6f (tolerance=%.1f%%)",
						message, expected, actual, relativeTolerance * 100));
	}

	private static double nanToZero(double v) {
		return Double.isNaN(v) ? 0.0 : v;
	}
}
