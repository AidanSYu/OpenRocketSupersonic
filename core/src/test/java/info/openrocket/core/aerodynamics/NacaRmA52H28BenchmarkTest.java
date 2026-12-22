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
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.SymmetricComponent;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.ValidationLedger;

/**
 * Regression-guarded benchmark: ORP foredrag vs NACA RM A52H28 figure-digitized data.
 * <p>
 * Source: NACA RM A52H28 (reissued as NACA Report 1386, 1958), "Investigation of the Drag of Various Axially
 * Symmetric Nose Shapes of Fineness Ratio 3 for Mach Numbers from 1.24 to 3.67"
 * (Eggers, Resnikoff, Dennis, 1953). Five nose shapes at L/D = 3.
 * <p>
 * Digitized data from Figures 11(b), 11(c), 15 of the report. Pixel coordinates
 * and provenance in paper/data/csv/NACA_RM_A52H28_digitized_points.csv.
 * <p>
 * This JUnit test ensures that a code change to SymmetricComponentCalc or
 * BarrowmanDragCalculator cannot silently regress the foredrag agreement.
 * Aggregate gate: mean absolute foredrag error &lt;= 0.010 (AGGREGATE_MAE_GATE); the measured
 * value is in the generated validation table (docs/validation).
 */
public class NacaRmA52H28BenchmarkTest {

	/** Aggregate gate on the mean absolute foredrag error across all shapes, in C_D. With the
	 *  Euler nose drag and laminar friction it is about half the gate. */
	private static final double AGGREGATE_MAE_GATE = 0.010;

	@BeforeAll
	static void setup() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		Injector injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	/** Reynolds number on the model length against Mach number, Report 1386 p. 4 (3.14e6 of the two runs at M 1.44). */
	private static double lengthReynolds(double mach) {
		return mach < 1.3 ? 2.42e6 : mach < 1.7 ? 3.14e6 : mach < 2.5 ? 2.01e6 : mach < 3.3 ? 4.00e6 : 3.45e6;
	}

	/**
	 * ORP's pressure drag plus the friction of a laminar boundary layer over the whole nose at the tunnel's
	 * Reynolds number, the estimate of Report 1386 itself: its schlieren pictures showed laminar flow over the
	 * cone at every Mach number and over most models at M 1.44 and 2 (at M 3.06 and 3.67 transition occurred
	 * on some, which the report does not list). Until 2026-12 the turbulent friction of a flight rocket at sea
	 * level was used, 0.01-0.02 too much drag.
	 */
	private double computeForedragCd(Rocket rocket, double mach) {
		var config = rocket.getSelectedConfiguration();
		var conditions = new FlightConditions(config);
		conditions.setMach(mach);
		conditions.setAOA(0.0);
		AerodynamicForces forces = new BarrowmanCalculator().getAerodynamicForces(config, conditions, new WarningSet());
		double wetted = 0;
		for (RocketComponent c : rocket) {
			if (c instanceof SymmetricComponent body) {
				wetted += body.getComponentWetArea();
			}
		}
		double temperature = 300 / (1 + 0.2 * mach * mach);
		double cf = BarrowmanDragCalculator.compressibleLaminarCf(mach, lengthReynolds(mach), temperature);
		return forces.getPressureCD() + cf * wetted / conditions.getRefArea();
	}

	// ================================================================
	// Per-shape pointwise comparison vs A52H28 digitized values
	// CsvSource: mach, C_DF_exp (digitized from figure), max_error_pct
	// ================================================================

	@ParameterizedTest(name = "LD-Haack M={0}: CDF_exp={1}")
	@CsvSource({
			"1.24, 0.085789, 40",
			"1.44, 0.098947, 35",
			"1.99, 0.086842, 40",
			"3.06, 0.082105, 35",
			"3.67, 0.082632, 35",
	})
	void testLdHaack(double mach, double cdfExp, double maxErrPct) {
		Rocket rocket = SupersonicTestRockets.makeNacaLdHaack();
		double cdfOrp = computeForedragCd(rocket, mach);
		double errPct = Math.abs(cdfOrp - cdfExp) / cdfExp * 100;
		assertTrue(errPct <= maxErrPct,
				String.format("LD-Haack M=%.2f: ORP=%.6f exp=%.6f err=%.1f%% > %.0f%%",
						mach, cdfOrp, cdfExp, errPct, maxErrPct));
	}

	@ParameterizedTest(name = "LV-Ogive M={0}: CDF_exp={1}")
	@CsvSource({
			"1.24, 0.116316, 35",
			"1.44, 0.118947, 35",
			"1.99, 0.112105, 35",
			"2.86, 0.099474, 25",
			"3.06, 0.098947, 25",
			"3.67, 0.095263, 25",
	})
	void testLvOgive(double mach, double cdfExp, double maxErrPct) {
		Rocket rocket = SupersonicTestRockets.makeNacaOgive();
		double cdfOrp = computeForedragCd(rocket, mach);
		double errPct = Math.abs(cdfOrp - cdfExp) / cdfExp * 100;
		assertTrue(errPct <= maxErrPct,
				String.format("LV-Ogive M=%.2f: ORP=%.6f exp=%.6f err=%.1f%% > %.0f%%",
						mach, cdfOrp, cdfExp, errPct, maxErrPct));
	}

	@ParameterizedTest(name = "Cone M={0}: CDF_exp={1}")
	@CsvSource({
			"1.24, 0.127970, 65",  // Transonic cone overprediction documented in a52h28_bias_isolation.md
			"1.44, 0.114931, 45",
			"1.99, 0.092718, 40",
			"3.06, 0.082094, 25",
	})
	void testCone(double mach, double cdfExp, double maxErrPct) {
		Rocket rocket = SupersonicTestRockets.makeNacaCone();
		double cdfOrp = computeForedragCd(rocket, mach);
		double errPct = Math.abs(cdfOrp - cdfExp) / cdfExp * 100;
		assertTrue(errPct <= maxErrPct,
				String.format("Cone M=%.2f: ORP=%.6f exp=%.6f err=%.1f%% > %.0f%%",
						mach, cdfOrp, cdfExp, errPct, maxErrPct));
	}

	@ParameterizedTest(name = "Paraboloid M={0}: CDF_exp={1}")
	@CsvSource({
			"1.24, 0.072436, 65",  // Paraboloid transonic overprediction
			"1.44, 0.088855, 35",
			"1.99, 0.092235, 25",
			"3.06, 0.083543, 25",
			"3.67, 0.083060, 25",
	})
	void testParaboloid(double mach, double cdfExp, double maxErrPct) {
		Rocket rocket = SupersonicTestRockets.makeNacaParaboloid();
		double cdfOrp = computeForedragCd(rocket, mach);
		double errPct = Math.abs(cdfOrp - cdfExp) / cdfExp * 100;
		assertTrue(errPct <= maxErrPct,
				String.format("Paraboloid M=%.2f: ORP=%.6f exp=%.6f err=%.1f%% > %.0f%%",
						mach, cdfOrp, cdfExp, errPct, maxErrPct));
	}

	@ParameterizedTest(name = "Quarter-Power M={0}: CDF_exp={1}")
	@CsvSource({
			"1.24, 0.137628, 40",
			"1.44, 0.164671, 35",
			"1.99, 0.203786, 25",
			"3.06, 0.234692, 25",
			"3.67, 0.236624, 25",
	})
	void testQuarterPower(double mach, double cdfExp, double maxErrPct) {
		Rocket rocket = SupersonicTestRockets.makeNacaPowerQuarter();
		double cdfOrp = computeForedragCd(rocket, mach);
		double errPct = Math.abs(cdfOrp - cdfExp) / cdfExp * 100;
		assertTrue(errPct <= maxErrPct,
				String.format("Quarter-Power M=%.2f: ORP=%.6f exp=%.6f err=%.1f%% > %.0f%%",
						mach, cdfOrp, cdfExp, errPct, maxErrPct));
	}

	// ================================================================
	// Aggregate gate: MAE across all shapes must stay below threshold
	// ================================================================

	@Test
	void testAggregateMAE() {
		double[][] data = {
				// {shapeId, mach, cdfExp} — shapeId: 0=LDHaack, 1=LVOgive, 2=Cone, 3=Paraboloid, 4=QuarterPower
				{0, 1.24, 0.085789}, {0, 1.44, 0.098947}, {0, 1.99, 0.086842}, {0, 3.06, 0.082105}, {0, 3.67, 0.082632},
				{1, 1.24, 0.116316}, {1, 1.44, 0.118947}, {1, 1.99, 0.112105}, {1, 2.86, 0.099474}, {1, 3.06, 0.098947}, {1, 3.67, 0.095263},
				{2, 1.24, 0.127970}, {2, 1.44, 0.114931}, {2, 1.99, 0.092718}, {2, 3.06, 0.082094},
				{3, 1.24, 0.072436}, {3, 1.44, 0.088855}, {3, 1.99, 0.092235}, {3, 3.06, 0.083543}, {3, 3.67, 0.083060},
				{4, 1.24, 0.137628}, {4, 1.44, 0.164671}, {4, 1.99, 0.203786}, {4, 3.06, 0.234692}, {4, 3.67, 0.236624},
		};

		Rocket[] rockets = {
				SupersonicTestRockets.makeNacaLdHaack(),
				SupersonicTestRockets.makeNacaOgive(),
				SupersonicTestRockets.makeNacaCone(),
				SupersonicTestRockets.makeNacaParaboloid(),
				SupersonicTestRockets.makeNacaPowerQuarter(),
		};

		double sumAbsError = 0;
		int count = 0;
		for (double[] row : data) {
			int shapeId = (int) row[0];
			double mach = row[1];
			double cdfExp = row[2];
			double cdfOrp = computeForedragCd(rockets[shapeId], mach);
			ValidationLedger.point("rm-a52h28-nose-foredrag",
					new String[] { "LD-Haack", "LV-Ogive", "Cone", "Paraboloid", "Quarter-Power" }[shapeId] + " M " + mach,
					cdfOrp, cdfExp);
			sumAbsError += Math.abs(cdfOrp - cdfExp);
			count++;
		}
		double mae = sumAbsError / count;

		TestLog.printf("NACA RM A52H28 aggregate MAE = %.4f across %d points (gate = %.4f)%n",
				mae, count, AGGREGATE_MAE_GATE);

		assertTrue(mae <= AGGREGATE_MAE_GATE,
				String.format("Aggregate MAE %.4f exceeds gate %.4f", mae, AGGREGATE_MAE_GATE));
	}
}
