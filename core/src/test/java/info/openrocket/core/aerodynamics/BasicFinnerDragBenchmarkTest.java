package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.ValidationLedger;

/**
 * Benchmark: ORP total CD vs ADA636861 Basic Finner aeroballistic data.
 * <p>
 * Source: Dupuis, A.D. and Hathaway, W., "Aeroballistic Range Tests of the
 * Basic Finner Reference Projectile at Supersonic Velocities,"
 * DREV-TM-9703, Defence Research Establishment Valcartier, Aug 1997.
 * DTIC Accession Number: ADA636861.
 * <p>
 * The Basic Finner (Army-Navy Basic Finner, ANF) is the standard calibration
 * body for missile/projectile aerodynamics: 10-deg cone + cylinder (L/D=10) +
 * 4 rectangular 1 x 1 cal fins. Each fin is a single wedge over the whole chord,
 * sharp at the leading edge (R 0.004 cal) and 0.08 cal thick at its blunt trailing
 * edge (ADA636861 p. 3 and Fig. 2; see {@link SupersonicTestRockets#makeBasicFinner()}).
 * <p>
 * CX0 = zero-yaw axial force coefficient (total drag at alpha=0), referenced
 * to body cross-section area S = pi*d^2/4. Data from multiple-fit analysis
 * of aeroballistic range free-flight, M 1.077 to 4.30.
 * <p>
 * History: 22.7% (2026-04-14), 11.9% after the Hart RM L52E06 transonic base-drag
 * re-anchor (2026-04-17), later 14.3% with the fins modelled as symmetric double
 * wedges with sharp trailing edges (15-23% low at M 1.8-3.1). The two-dimensional fin
 * trailing-edge base drag (2026-10) modelled the stated section: the four blunt
 * trailing edges (0.41 of the reference area) charged as two-dimensional bases
 * ({@link TwoDimensionalBaseDrag}), the single-wedge wave drag (K = 1 instead of
 * the double wedge's 4) and the stated leading-edge radius: MAPE 7.6%, with
 * +8% / +15% at M 1.08 / 1.29 and -7..-8% at M 1.8-2.7. The finned-body base
 * augmentation (BarrowmanDragCalculator FINNED_BASE_K = 0.55) was calibrated to this
 * vehicle while its fin trailing edges were taken as sharp, so part of it now
 * double-counts the trailing-edge base drag; without it the MAPE is 9.7%
 * (-19% at M 1.8-2.4, -2..-3% at M 1.08-1.29).
 */
public class BasicFinnerDragBenchmarkTest {

	/** Loose MAPE gate (30%), kept to catch gross regressions; the tight gate is
	 * {@link #testMapeTightGate()}. Do NOT tune model constants to this
	 * vehicle: every constant of the fin trailing-edge law comes from other data. */
	private static final double MAPE_GATE_PCT = 30.0;

	@BeforeAll
	static void setup() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		Injector injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	private double computeTotalCd(double mach) {
		Rocket rocket = SupersonicTestRockets.makeBasicFinner();
		var config = rocket.getSelectedConfiguration();
		var calc = new BarrowmanCalculator();
		var conditions = new FlightConditions(config);
		conditions.setMach(mach);
		conditions.setAOA(0.0);
		AerodynamicForces forces = calc.getAerodynamicForces(config, conditions, new WarningSet());
		return forces.getCD();
	}

	private double[] computeComponents(double mach) {
		Rocket rocket = SupersonicTestRockets.makeBasicFinner();
		var config = rocket.getSelectedConfiguration();
		var calc = new BarrowmanCalculator();
		var conditions = new FlightConditions(config);
		conditions.setMach(mach);
		conditions.setAOA(0.0);
		AerodynamicForces forces = calc.getAerodynamicForces(config, conditions, new WarningSet());
		return new double[] {
				forces.getFrictionCD(), forces.getPressureCD(),
				forces.getBaseCD(), forces.getCD()
		};
	}

	// ================================================================
	// ADA636861 multiple-fit CX0 data (8 points, M 1.077 to 4.30)
	// Per-point tolerances set at current error + margin for regression.
	// ================================================================

	@ParameterizedTest(name = "Basic Finner M={0}: CX0_exp={1}")
	@CsvSource({
			// 2026-10: +8.3 / +14.6 / -7.4 / -8.1 / -6.7 / -0.9 / +7.8 / +7.5 %
			"1.077, 0.863, 13",
			"1.293, 0.731, 19",
			"1.832, 0.585, 12",
			"2.375, 0.484, 12",
			"2.718, 0.435, 11",
			"3.147, 0.373, 6",
			"3.734, 0.309, 12",
			"4.300, 0.271, 12",
	})
	void testCx0VsADA636861(double mach, double cx0Exp, double tolPct) {
		double cdOrp = computeTotalCd(mach);
		double errPct = Math.abs(cdOrp - cx0Exp) / cx0Exp * 100;

		TestLog.printf("Basic Finner M=%.3f: ADA636861=%.3f ORP=%.3f err=%+.1f%%%n",
				mach, cx0Exp, cdOrp, (cdOrp - cx0Exp) / cx0Exp * 100);

		assertTrue(errPct <= tolPct,
				String.format("Basic Finner M=%.3f: ORP=%.4f exp=%.4f err=%.1f%% > %.0f%%",
						mach, cdOrp, cx0Exp, errPct, tolPct));
	}

	// ================================================================
	// Full diagnostic with component breakdown + MAPE gate
	// ================================================================

	@Test
	void testDiagnosticAndMAPE() {
		double[][] data = {
				{ 1.077, 0.863 },
				{ 1.293, 0.731 },
				{ 1.832, 0.585 },
				{ 2.375, 0.484 },
				{ 2.718, 0.435 },
				{ 3.147, 0.373 },
				{ 3.734, 0.309 },
				{ 4.300, 0.271 },
		};

		double sumAbsPctErr = 0;
		StringBuilder sb = new StringBuilder();
		sb.append("=== Basic Finner CX0 Benchmark (ADA636861) ===\n");
		sb.append(String.format("%-8s %-8s %-8s %-10s %-8s %-8s %-8s%n",
				"Mach", "CX0_exp", "CD_orp", "err%", "fric", "press", "base"));

		for (double[] row : data) {
			double mach = row[0];
			double cx0Exp = row[1];
			double[] comp = computeComponents(mach);
			double cdOrp = comp[3];
			double bias = (cdOrp - cx0Exp) / cx0Exp * 100;
			sumAbsPctErr += Math.abs(bias);
			sb.append(String.format("%-8.3f %-8.3f %-8.3f %+-9.1f%% %-8.4f %-8.4f %-8.4f%n",
					mach, cx0Exp, cdOrp, bias, comp[0], comp[1], comp[2]));
		}

		double mape = sumAbsPctErr / data.length;
		sb.append(String.format("%nMAPE = %.1f%% (gate = %.0f%%)", mape, MAPE_GATE_PCT));
		TestLog.println(sb);

		assertTrue(mape <= MAPE_GATE_PCT,
				String.format("Basic Finner MAPE %.1f%% exceeds gate %.0f%%", mape, MAPE_GATE_PCT));
	}

	/**
	 * Regression lock: tight MAPE gate.
	 * <p>
	 * History: removing the Lamb-Oberkampf Reynolds correction (2026-04) moved
	 * Basic Finner MAPE 11.8 % → 11.3 %; the Hart RM L52E06 re-anchor of the
	 * transonic base-drag polynomial (2026-04-17) moved it 11.3 % → 11.9 %
	 * (+0.6 pp, within its non-regression allowance of +2 pp). The gate was
	 * then set at 14 % (a change exceeding it implies a non-trivial supersonic
	 * drag regression that should not be quietly accepted alongside a
	 * base-drag anchoring tweak).
	 * <p>
	 * The existing {@link #testDiagnosticAndMAPE()} keeps the loose 30 %
	 * scatter gate. This test adds the tight gate so a regression that
	 * still clears the loose gate will surface here. The two-dimensional fin
	 * trailing-edge base drag (2026-10: blunt trailing edges as two-dimensional
	 * bases, the stated single-wedge section) brought the MAPE from 14.3 % to
	 * 7.6 % and the gate from 14 % to 9 %. Base-drag source: Hart, NACA RM L52E06.
	 */
	@Test
	void testMapeTightGate() {
		double[][] data = {
				{ 1.077, 0.863 },
				{ 1.293, 0.731 },
				{ 1.832, 0.585 },
				{ 2.375, 0.484 },
				{ 2.718, 0.435 },
				{ 3.147, 0.373 },
				{ 3.734, 0.309 },
				{ 4.300, 0.271 },
		};
		double sumAbsPctErr = 0;
		ValidationLedger.begin("basic-finner-cx0");
		for (double[] row : data) {
			double cdOrp = computeTotalCd(row[0]);
			ValidationLedger.point("basic-finner-cx0", "M " + row[0], cdOrp, row[1]);
			sumAbsPctErr += Math.abs(cdOrp - row[1]) / row[1] * 100;
		}
		double mape = sumAbsPctErr / data.length;
		double tightGate = 9.0;
		assertTrue(mape <= tightGate,
				String.format("Basic Finner MAPE %.2f%% exceeds the tight gate %.1f%% (2026-10: 7.6%% "
						+ "with the blunt trailing edges modelled, 14.3%% before). A change past it is "
						+ "a non-trivial supersonic drag regression even though it may still clear the "
						+ "loose 30%% gate in testDiagnosticAndMAPE.",
						mape, tightGate));
	}

	// ================================================================
	// Trend tests
	// ================================================================

	@Test
	void testSupersonicDragDecline() {
		double cd15 = computeTotalCd(1.5);
		double cd25 = computeTotalCd(2.5);
		double cd35 = computeTotalCd(3.5);
		assertTrue(cd15 > cd25,
				String.format("CD should decrease: CD(M=1.5)=%.4f > CD(M=2.5)=%.4f", cd15, cd25));
		assertTrue(cd25 > cd35,
				String.format("CD should decrease: CD(M=2.5)=%.4f > CD(M=3.5)=%.4f", cd25, cd35));
	}

	@Test
	void testComponentBreakdownSanity() {
		double[] comp = computeComponents(2.0);
		double friction = comp[0], pressure = comp[1], base = comp[2], total = comp[3];

		TestLog.printf("Basic Finner M=2.0: friction=%.4f pressure=%.4f base=%.4f total=%.4f%n",
				friction, pressure, base, total);

		assertTrue(friction > 0, "Friction CD must be positive");
		assertTrue(pressure > 0, "Pressure CD must be positive");
		assertTrue(base > 0, "Base CD must be positive");
		assertTrue(pressure > friction,
				String.format("Wave drag (%.4f) should exceed friction (%.4f) at M=2", pressure, friction));
	}
}
