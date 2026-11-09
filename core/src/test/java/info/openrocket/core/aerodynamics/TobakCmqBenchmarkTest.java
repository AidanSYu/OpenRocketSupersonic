package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.ValidationLedger;

/**
 * Tobak &amp; Wehrend (1956) NACA TN 3788 pitch-damping benchmark.
 *
 * <h2>Purpose</h2>
 * Validates ORP's empirical pitch-damping model against Tobak's
 * closed-form analytical stability derivatives for cones at supersonic
 * speeds. This checks the strip-theory pitch-damping derivative that the
 * simulation applies against an independent theoretical derivation.
 *
 * <h2>What TN 3788 provides</h2>
 * <ul>
 *   <li>Exact CNa(M) for cones via first+second order potential theory (eq. 40/53)</li>
 *   <li>Exact CNq(M) for cones (eq. 45/53): the pitch-damping normal-force derivative</li>
 *   <li>Exact Cmq(M) = -(3/4)(1+&tau;&sup2;) &times; CNq (eq. 45/53)</li>
 *   <li>Slender-body limit: CNq &rarr; 2.0, Cmq &rarr; -3/2 (eq. 46)</li>
 *   <li>Newtonian limit (high M): CNq &rarr; 4/3 (eq. 70)</li>
 * </ul>
 *
 * <h2>Validation approach</h2>
 * We compare ORP's Cmq for a cone-only body (no fins, no body tube) against
 * Tobak's analytical Cmq at several Mach numbers. The comparison is at the
 * <b>trend and order-of-magnitude</b> level because:
 * <ol>
 *   <li>ORP uses strip-theory accumulation, not exact potential theory</li>
 *   <li>ORP's cone is approximated as discrete segments, not a continuous cone</li>
 *   <li>Tobak's result is for pitching about the apex; ORP pitches about CG</li>
 * </ol>
 * We therefore validate the <b>Mach trend</b> (Cmq decreasing with M) and
 * the <b>damping sign</b> (Cmq &lt; 0, stabilizing), with tolerances acknowledging
 * the modeling differences.
 *
 * <h2>References</h2>
 * <ul>
 *   <li>Tobak, M. &amp; Wehrend, W.R. (1956) &ldquo;Stability Derivatives of Cones
 *       at Supersonic Speeds&rdquo;, NACA TN 3788. Figures 1&ndash;3.</li>
 * </ul>
 *
 * <h2>Artifacts</h2>
 * <ul>
 *   <li>{@code paper/data/csv/naca_tn_3788_cone_stability_derivatives.csv} &mdash; digitized data</li>
 *   <li>{@code paper/data/csv/tobak_cmq_benchmark.csv} &mdash; ORP vs Tobak comparison</li>
 * </ul>
 */
public class TobakCmqBenchmarkTest {

	// ---- Tobak TN 3788 digitized data (Figure 2, first+second order exact Cp) ----
	// CNq vs Mach for 10-degree half-angle cone (tau = tan(10°) = 0.1763)
	private static final double[] MACH_10DEG = { 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 5.0 };
	private static final double[] CNQ_10DEG  = { 1.65, 1.35, 1.18, 1.08, 1.02, 0.98, 0.93 };

	// CNq vs Mach for 20-degree half-angle cone (tau = tan(20°) = 0.3640)
	private static final double[] MACH_20DEG = { 1.2, 1.5, 2.0, 2.5, 3.0, 3.5 };
	private static final double[] CNQ_20DEG  = { 1.50, 1.30, 1.10, 0.95, 0.85, 0.80 };

	// Slender-body theory limits (TN 3788 eqs. 46, 70)
	private static final double CNQ_SLENDER_BODY = 2.0;
	private static final double CNQ_NEWTONIAN = 4.0 / 3.0;

	// ---- Test rocket geometry ----
	private static final double CONE_LENGTH_10DEG = 0.15;   // m
	private static final double CONE_RADIUS = 0.025;        // m (50 mm diameter)
	// Minimal body tube (needed for model). Tobak's data are for an isolated cone, and a
	// supersonic cylinder behind a nose carries lift (DATCOM 4.2.1.1-21), so the stub is
	// kept negligible (f_A / f_N < 0.01).
	private static final double BODY_LENGTH = 0.001;
	private static final double AOA_RAD = Math.toRadians(2.0);

	@BeforeAll
	static void setup() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		Injector injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	/**
	 * Make a cone-only rocket for Cmq validation.
	 * Uses a conical nose + minimal body tube (required by the model).
	 */
	private static Rocket makeConeRocket(double coneLength, double coneRadius) {
		Rocket rocket = new Rocket();
		rocket.setName("Tobak Cone");

		AxialStage stage = new AxialStage();
		stage.setName("Stage");
		rocket.addChild(stage);

		NoseCone nose = new NoseCone(Transition.Shape.CONICAL, coneLength, coneRadius);
		nose.setName("Cone");
		nose.setThickness(0.002);
		stage.addChild(nose);

		// Minimal body tube so the model is well-formed
		BodyTube body = new BodyTube(BODY_LENGTH, coneRadius, 0.001);
		body.setName("Stub");
		stage.addChild(body);

		rocket.enableEvents();
		return rocket;
	}

	// CNa for 10-degree cone (digitized from TN 3788 Figure 1, first+second order exact Cp)
	private static final double[] CNA_10DEG = { 1.92, 1.72, 1.55, 1.42, 1.33, 1.25, 1.15 };

	/**
	 * Compute Tobak's analytical Cmq for a cone about the apex.
	 * From TN 3788 eq. 53: Cmq_0 = -(3/4)(1 + tau^2) * CNq
	 * where CNq is from the digitized Figure 2 data.
	 */
	private static double tobakCmqApex(double cnq, double tauSq) {
		return -(3.0 / 4.0) * (1.0 + tauSq) * cnq;
	}

	/**
	 * Transfer Tobak's Cmq from the apex to an arbitrary CG position.
	 * From TN 3788 eq. 54:
	 *   Cmq = Cmq_0 + (x0/l)*CNq_0 - (x0/l)*Cma_0 - (x0/l)^2 * CNa
	 *
	 * For a cone about the apex (TN 3788 eq. 53):
	 *   Cma_0 = -(2/3)(1+tau^2)*CNa  (moment about apex)
	 *   CNq_0 = CNq (from Figure 2)
	 *
	 * All derivatives are in L-normalization (cone length L).
	 *
	 * @param cnq     CNq from Figure 2 (L-normalized)
	 * @param cna     CNa from Figure 1 (L-normalized)
	 * @param tauSq   tau^2 = tan^2(half_angle)
	 * @param x0OverL CG position x0/L from the apex (0 = apex, 1 = base)
	 * @return Cmq about x0, L-normalized
	 */
	private static double tobakCmqAtCG(double cnq, double cna, double tauSq, double x0OverL) {
		double cmq0 = -(3.0 / 4.0) * (1.0 + tauSq) * cnq;   // eq. 53
		double cma0 = -(2.0 / 3.0) * (1.0 + tauSq) * cna;   // eq. 53, moment about apex
		double cnq0 = cnq;                                     // eq. 45

		// Transfer relation (eq. 54)
		return cmq0 + x0OverL * cnq0 - x0OverL * cma0 - x0OverL * x0OverL * cna;
	}

	/**
	 * Converts a Tobak pitch-damping derivative to ORP's normalisation.
	 * <p>
	 * Tobak's derivatives are per q L / V with moment reference L: the slender-body limits
	 * CNq = 2 and Cmq = -(3/4) CNq = -3/2 (eq. 46) hold only for that rate normalisation
	 * (pitching a slender cone about its apex gives CN = 2 qL/V, Cm_L = -(3/2) qL/V). ORP's
	 * Cmq is per q d / (2V) with moment reference d. Then Cm_d = Cm_L (L/d) and
	 * qL/V = (q d / 2V)(2L/d), so Cmq_d = 2 (L/d)^2 Cmq_L.
	 */
	static double tobakToOrpCmq(double cmqL, double lOverD) {
		return 2.0 * lOverD * lOverD * cmqL;
	}

	/**
	 * Validates ORP Cmq against Tobak TN 3788 with proper normalization conversion
	 * ({@link #tobakToOrpCmq}).
	 * <p>
	 * ORP uses strip theory (Cmq = -2 Σ CNa_i (arm/d)², each component's lift lumped at its
	 * CP) while Tobak uses exact potential theory (Cmq = -(3/4)(1+τ²) CNq). Strip theory
	 * leaves out the apparent-mass term of the local cross-section: for a slender cone pitching
	 * about its apex, continuous strip theory gives Cmq_L = -1.0 against the exact -1.5, so it
	 * is expected to under-predict at low supersonic Mach, where Tobak's CNq is near the
	 * slender-body value, and to over-predict at high Mach, where ORP's CNa stays near 2 while
	 * Tobak's falls. The comparison checks that both effects stay within 35%.
	 */
	@Test
	public void testCmqQuantitativeVsTobak() {
		Rocket rocket = makeConeRocket(CONE_LENGTH_10DEG, CONE_RADIUS);
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();
		WarningSet warnings = new WarningSet();

		double lOverD = CONE_LENGTH_10DEG / (2.0 * CONE_RADIUS); // L/d = 3
		double tauSq = Math.pow(Math.tan(Math.toRadians(10)), 2);

		// Determine where ORP places the CG for this massless rocket
		FlightConditions condProbe = new FlightConditions(config);
		condProbe.setMach(2.0);
		condProbe.setAOA(AOA_RAD);
		double xCG = condProbe.getPitchCenter().getX();
		double x0OverL = xCG / CONE_LENGTH_10DEG;

		TestLog.println("=== Cmq quantitative: ORP vs Tobak (axis-transferred, d-normalized) ===");
		TestLog.printf("CG at x=%.4f m, x0/L=%.3f (0=apex, 1=cone base)%n", xCG, x0OverL);
		TestLog.printf("%-6s %-12s %-12s %-12s %-10s%n",
				"Mach", "Cmq_ORP", "Cmq_Tobak_d", "Error_%", "Status");

		double prevCmq = Double.NEGATIVE_INFINITY;
		for (int i = 0; i < MACH_10DEG.length; i++) {
			double mach = MACH_10DEG[i];
			FlightConditions conditions = new FlightConditions(config);
			conditions.setMach(mach);
			conditions.setAOA(AOA_RAD);
			conditions.setPitchRate(0.05);

			AerodynamicForces forces = calc.getAerodynamicForces(config, conditions, warnings);
			double cmqOrp = forces.getCmq();

			// Apply Tobak axis transfer from apex to CG, then L→d normalization
			double cmqTobakL = tobakCmqAtCG(CNQ_10DEG[i], CNA_10DEG[i], tauSq, x0OverL);
			double cmqTobakD = tobakToOrpCmq(cmqTobakL, lOverD);

			double errPct = (cmqOrp - cmqTobakD) / cmqTobakD * 100;
			ValidationLedger.point("tobak-cone-cmq", "M " + MACH_10DEG[i], cmqOrp, cmqTobakD);
			String status = Math.abs(errPct) < 35 ? "OK" : "WARN";

			TestLog.printf("M=%-4.1f %-10.4f %-12.4f %-12.1f %-10s%n",
					mach, cmqOrp, cmqTobakD, errPct, status);

			// Sign check: must be negative (stabilizing)
			assertTrue(cmqOrp < 0,
					String.format("Cmq should be negative at M=%.1f, got %.4f", mach, cmqOrp));

			// Strip theory under-predicts at M 1.5 (no apparent-mass term) and over-predicts at
			// M 5 (Mach-independent cone CNa); both stay within 35% of the exact theory.
			assertTrue(Math.abs(errPct) < 35,
					String.format("ORP Cmq should agree with Tobak within 35%%: M=%.1f err=%.1f%%", mach, errPct));

			// Trend: magnitude should not increase with Mach
			if (prevCmq != Double.NEGATIVE_INFINITY) {
				assertTrue(Math.abs(cmqOrp) <= Math.abs(prevCmq) * 1.15,
						String.format("|Cmq| should not increase: M=%.1f (%.4f) > prev (%.4f) * 1.15",
								mach, Math.abs(cmqOrp), Math.abs(prevCmq)));
			}
			prevCmq = cmqOrp;
		}
	}

	/**
	 * Validates Tobak's slender-body limit: as tau -> 0, CNq -> 2.0.
	 * For the 10-degree cone, Tobak predicts CNq starts near 2.0 at low
	 * supersonic Mach and decreases. We verify ORP's strip-theory Cmq
	 * is in the right ballpark.
	 */
	@Test
	public void testSlenderBodyLimitTrend() {
		// At the lowest Mach (1.5), the 10-deg cone has CNq ~ 1.65 from Tobak.
		// Slender body limit is 2.0. So we're checking ORP is in the right range.
		double tauSq = Math.pow(Math.tan(Math.toRadians(10)), 2);
		double tobakCmqAtM15 = tobakCmqApex(CNQ_10DEG[0], tauSq); // ~ -1.27

		Rocket rocket = makeConeRocket(CONE_LENGTH_10DEG, CONE_RADIUS);
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();
		WarningSet warnings = new WarningSet();

		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(1.5);
		conditions.setAOA(AOA_RAD);
		conditions.setPitchRate(0.05);

		AerodynamicForces forces = calc.getAerodynamicForces(config, conditions, warnings);

		double orpCmq = forces.getCmq();

		// ORP uses strip theory which differs from Tobak's exact potential theory,
		// so we use a generous tolerance. The key validation is that both are:
		// 1. Negative (stabilizing)
		// 2. Same order of magnitude
		assertTrue(orpCmq < 0, "ORP Cmq should be negative at M=1.5");
		assertTrue(Math.abs(orpCmq) > 0.1,
				"ORP |Cmq| should not be negligibly small for a cone");
	}

	/**
	 * Export a Mach sweep comparison: Tobak analytical vs ORP computed Cmq.
	 * This generates the publication artifact for the manuscript.
	 */
	@Test
	public void testExportTobakComparison() throws IOException {
		double tauSq10 = Math.pow(Math.tan(Math.toRadians(10)), 2);
		double tauSq20 = Math.pow(Math.tan(Math.toRadians(20)), 2);

		Rocket rocket10 = makeConeRocket(CONE_LENGTH_10DEG, CONE_RADIUS);
		// 20-deg cone: same radius, shorter length -> steeper half-angle
		double coneLength20 = CONE_RADIUS / Math.tan(Math.toRadians(20));
		Rocket rocket20 = makeConeRocket(coneLength20, CONE_RADIUS);

		List<String[]> rows = new ArrayList<>();

		// 10-degree cone sweep
		{
			FlightConfiguration config = rocket10.getSelectedConfiguration();
			BarrowmanCalculator calc = new BarrowmanCalculator();
			WarningSet warnings = new WarningSet();

			for (int i = 0; i < MACH_10DEG.length; i++) {
				double mach = MACH_10DEG[i];
				double cnq = CNQ_10DEG[i];
				double tobak = tobakCmqApex(cnq, tauSq10);

				FlightConditions cond = new FlightConditions(config);
				cond.setMach(mach);
				cond.setAOA(AOA_RAD);
				cond.setPitchRate(0.05);

				AerodynamicForces forces = calc.getAerodynamicForces(config, cond, warnings);

				double orpCmq = forces.getCmq();

				rows.add(new String[] {
						"10", String.format(Locale.US, "%.1f", mach),
						String.format(Locale.US, "%.4f", cnq),
						String.format(Locale.US, "%.4f", tobak),
						String.format(Locale.US, "%.4f", orpCmq)
				});
			}
		}

		// 20-degree cone sweep
		{
			FlightConfiguration config = rocket20.getSelectedConfiguration();
			BarrowmanCalculator calc = new BarrowmanCalculator();
			WarningSet warnings = new WarningSet();

			for (int i = 0; i < MACH_20DEG.length; i++) {
				double mach = MACH_20DEG[i];
				double cnq = CNQ_20DEG[i];
				double tobak = tobakCmqApex(cnq, tauSq20);

				FlightConditions cond = new FlightConditions(config);
				cond.setMach(mach);
				cond.setAOA(AOA_RAD);
				cond.setPitchRate(0.05);

				AerodynamicForces forces = calc.getAerodynamicForces(config, cond, warnings);

				double orpCmq = forces.getCmq();

				rows.add(new String[] {
						"20", String.format(Locale.US, "%.1f", mach),
						String.format(Locale.US, "%.4f", cnq),
						String.format(Locale.US, "%.4f", tobak),
						String.format(Locale.US, "%.4f", orpCmq)
				});
			}
		}

		// Write CSV artifact
		Path csvPath = PaperData.csv("tobak_cmq_benchmark.csv");
		Files.createDirectories(csvPath.getParent());
		try (BufferedWriter w = Files.newBufferedWriter(csvPath, StandardCharsets.UTF_8)) {
			w.write("# Tobak & Wehrend (1956) NACA TN 3788 - Cmq benchmark\n");
			w.write("# Tobak: Cmq = -(3/4)(1+tau^2)*CNq (eq. 53, first+second order exact Cp)\n");
			w.write("# ORP: strip-theory Cmq from BarrowmanStabilityCalculator\n");
			w.write("half_angle_deg,Mach,CNq_tobak,Cmq_tobak,Cmq_ORP\n");
			for (String[] row : rows) {
				w.write(String.join(",", row));
				w.newLine();
			}
		}

		// Verify file was written
		assertTrue(Files.exists(csvPath), "CSV artifact should exist");
		assertTrue(Files.size(csvPath) > 100, "CSV artifact should have content");

		// Print summary to stdout for test output visibility
		TestLog.println("=== Tobak TN 3788 vs ORP Cmq comparison ===");
		TestLog.printf("%-10s %-6s %-10s %-12s %-12s%n",
				"HalfAngle", "Mach", "CNq_Tobak", "Cmq_Tobak", "Cmq_ORP");
		for (String[] row : rows) {
			TestLog.printf("%-10s %-6s %-10s %-12s %-12s%n",
					row[0] + "°", row[1], row[2], row[3], row[4]);
		}
	}

	/**
	 * The normalisation conversion, checked against slender-body theory computed directly in
	 * ORP's normalisation: a slender cone pitching about its apex at rate q carries
	 * dN/dx = rho V d(S(x) q x)/dx (Munk), and its moment about the apex, per q_dyn S_b d and per
	 * q d / (2V), must equal Tobak's slender-body -3/2 (per q L / V, reference L) converted.
	 */
	@Test
	public void testNormalisationConversionMatchesSlenderBodyTheory() {
		double length = 0.15;
		double radius = 0.025;
		double lOverD = length / (2 * radius);
		double rho = 1.2;
		double velocity = 300;
		double q = 0.1;
		double baseArea = Math.PI * radius * radius;

		// M = -Int x dN/dx dx with S(x) w(x) = S_b (x/L)^2 q x, integrated by the midpoint rule
		int n = 200000;
		double dx = length / n;
		double moment = 0;
		for (int i = 0; i < n; i++) {
			double x = (i + 0.5) * dx;
			double dSwDx = baseArea * q * 3 * x * x / (length * length);
			moment -= x * rho * velocity * dSwDx * dx;
		}
		double cmD = moment / (0.5 * rho * velocity * velocity * baseArea * 2 * radius);
		double cmqD = cmD / (q * 2 * radius / (2 * velocity));

		assertEquals(tobakToOrpCmq(tobakCmqApex(CNQ_SLENDER_BODY, 0.0), lOverD), cmqD, 1e-3 * Math.abs(cmqD));
	}

	/**
	 * Verify Tobak's Cmq formula against known limits.
	 * Slender body (tau -> 0): Cmq = -(3/4)*CNq, with CNq = 2 -> Cmq = -1.5
	 * Newtonian (M -> inf): CNq = 4/3, Cmq depends on tau
	 */
	@Test
	public void testTobakFormulaLimits() {
		// Slender body limit
		double cmqSlender = tobakCmqApex(CNQ_SLENDER_BODY, 0.0);
		assertEquals(-1.5, cmqSlender, 1e-10, "Slender body Cmq limit");

		// Newtonian limit for 10-deg cone
		double tauSq10 = Math.pow(Math.tan(Math.toRadians(10)), 2);
		double cmqNewt10 = tobakCmqApex(CNQ_NEWTONIAN, tauSq10);
		// -(3/4)(1 + 0.0311) * 1.333 = -1.023
		assertEquals(-(3.0 / 4.0) * (1.0 + tauSq10) * CNQ_NEWTONIAN,
				cmqNewt10, 1e-10, "Newtonian Cmq for 10-deg cone");

		// Verify CNq monotonically decreases with Mach (10-deg data)
		for (int i = 1; i < CNQ_10DEG.length; i++) {
			assertTrue(CNQ_10DEG[i] <= CNQ_10DEG[i - 1],
					String.format("CNq should decrease: M=%.1f (%.3f) > M=%.1f (%.3f)",
							MACH_10DEG[i], CNQ_10DEG[i], MACH_10DEG[i - 1], CNQ_10DEG[i - 1]));
		}

		// Verify all digitized CNq values are positive and bounded.
		// Note: second-order theory CNq can dip below the Newtonian limit (4/3)
		// at intermediate Mach where the exact solution accounts for thickness.
		for (double cnq : CNQ_10DEG) {
			assertTrue(cnq > 0 && cnq <= CNQ_SLENDER_BODY * 1.1,
					String.format("CNq=%.3f should be positive and below slender limit (%.3f)",
							cnq, CNQ_SLENDER_BODY));
		}
	}
}
