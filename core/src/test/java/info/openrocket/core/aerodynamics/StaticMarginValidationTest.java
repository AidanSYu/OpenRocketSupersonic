package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.ValidationLedger;

/**
 * Supersonic whole-vehicle normal-force slope and center of pressure against wind-tunnel and
 * free-flight data (see {@link StaticMarginReferenceData}).
 * <p>
 * The Arcas checks start at M 1.8: at M 1.5 the fins are at the edge of the NACA Report
 * 1307 supersonic regime (beta A (1 + lambda) (1 / (beta m) + 1) = 4.2, eq. 22), where
 * panel-tip effects that strip theory omits reach the root, and the model overpredicts CNa.
 */
public class StaticMarginValidationTest {

	@BeforeAll
	static void setup() {
		Application.setInjector(Guice.createInjector(new ServicesForTesting(), new PluginModule()));
	}

	@Test
	void arcasNormalForceSlopeMatchesTnD4014() {
		Rocket rocket = StaticMarginReferenceData.makeArcasWindTunnelModel();
		double sum = 0;
		int n = 0;
		StringBuilder rows = new StringBuilder();
		ValidationLedger.begin("arcas-cna");
		for (double[] r : StaticMarginReferenceData.ARCAS_SUPERSONIC) {
			if (r[0] < 1.8) {
				continue;
			}
			// Secant slope over 0-4 deg, as read from the CN(alpha) curves
			double cnaPerDeg = StaticMarginReferenceData.evaluate(rocket, r[0], 4.0)[0] * Math.PI / 180;
			ValidationLedger.point("arcas-cna", "M " + r[0], cnaPerDeg, r[1]);
			double err = (cnaPerDeg - r[1]) / r[1];
			sum += Math.abs(err);
			n++;
			rows.append(String.format(" M%.2f %.3f/%.3f", r[0], cnaPerDeg, r[1]));
		}
		double mape = 100 * sum / n;
		assertTrue(mape <= 15.0, String.format("Arcas CNa MAPE %.1f%% (model/data):%s", mape, rows));
	}

	@Test
	void arcasCenterOfPressureMatchesTnD4014() {
		Rocket rocket = StaticMarginReferenceData.makeArcasWindTunnelModel();
		ValidationLedger.begin("arcas-xcp");
		double sum = 0;
		int n = 0;
		StringBuilder rows = new StringBuilder();
		for (double[] r : StaticMarginReferenceData.ARCAS_SUPERSONIC) {
			if (r[0] < 1.8) {
				continue;
			}
			double xcp = 100 * StaticMarginReferenceData.evaluate(rocket, r[0], 1.0)[1]
					/ StaticMarginReferenceData.ARCAS_LENGTH;
			ValidationLedger.point("arcas-xcp", "M " + r[0], xcp, r[2]);
			sum += Math.abs(xcp - r[2]);
			n++;
			rows.append(String.format(" M%.2f %.1f/%.1f", r[0], xcp, r[2]));
		}
		double mae = sum / n;
		assertTrue(mae <= 3.0, String.format("Arcas xCP MAE %.2f %%L (model/data):%s", mae, rows));
	}

	@Test
	void basicFinnerNormalForceSlopeMatchesRangeData() {
		Rocket rocket = SupersonicTestRockets.makeBasicFinner();
		double sum = 0;
		StringBuilder rows = new StringBuilder();
		for (double[] r : StaticMarginReferenceData.BASIC_FINNER_RANGE) {
			double cna = StaticMarginReferenceData.evaluate(rocket, r[0], 0.0)[0];
			sum += Math.abs(cna - r[1]) / r[1];
			rows.append(String.format(" M%.2f %.2f/%.2f", r[0], cna, r[1]));
		}
		double mape = 100 * sum / StaticMarginReferenceData.BASIC_FINNER_RANGE.length;
		TestLog.println("Basic Finner CNa (Table IX) model/data:" + rows + String.format(" MAPE %.1f%%", mape));
		assertTrue(mape <= 12.0, String.format("Basic Finner CNa MAPE %.1f%% (model/data):%s", mape, rows));
	}

	/**
	 * Basic Finner CNa compared at the yaw level of the range reductions. ADA636861 Table IX
	 * fitted CN = CNa alpha with the cubic term held at zero, so each CNa is the effective
	 * linear coefficient at the yaw the models flew (quasi-linear theory: the effective linear
	 * coefficient of a nonlinear force is its value at the effective yaw, for which the range
	 * reduction reports the mean squared yaw; Murphy, "Free Flight Motion of Symmetric
	 * Missiles", BRL Report 1216, 1963). The model is compared by its secant CN(alpha) / alpha
	 * at alpha = sqrt(DBSQ). The model's nonlinearity at these angles is mostly the body's
	 * viscous crossflow lift (Jorgensen, NASA TR R-474), whose growth from 2 to 4 deg matches
	 * Landrum's finless cone-cylinder within a few percent
	 * ({@link SupersonicBodyLiftValidationTest}). The difference matters at M 3.73 and 4.30, where
	 * the mean squared yaw was 10 deg^2 and the zero-alpha slope is 11 % below the data: at the
	 * flown yaw the model is 5 and 4 % below. The body's own linear lift, checked on cone-cylinder
	 * data in {@link SupersonicBodyLiftValidationTest}, is not the cause.
	 */
	@Test
	void basicFinnerNormalForceAtTheRangeYawLevelMatchesRangeData() {
		Rocket rocket = SupersonicTestRockets.makeBasicFinner();
		double sum = 0;
		double worstHigh = 0;
		StringBuilder rows = new StringBuilder();
		for (int i = 0; i < StaticMarginReferenceData.BASIC_FINNER_RANGE.length; i++) {
			double[] r = StaticMarginReferenceData.BASIC_FINNER_RANGE[i];
			double yawDeg = Math.sqrt(StaticMarginReferenceData.BASIC_FINNER_RANGE_MEAN_SQUARED_YAW[i]);
			double secant = StaticMarginReferenceData.evaluate(rocket, r[0], yawDeg)[0];
			if (i == 0) {
				ValidationLedger.begin("basic-finner-cna");
			}
			ValidationLedger.point("basic-finner-cna", "M " + r[0], secant, r[1]);
			double err = (secant - r[1]) / r[1];
			sum += Math.abs(err);
			if (r[0] > 1.5) {
				worstHigh = Math.max(worstHigh, Math.abs(err));
			}
			rows.append(String.format(" M%.2f@%.1fdeg %.2f/%.2f (%+.1f%%)", r[0], yawDeg, secant, r[1], 100 * err));
		}
		double mape = 100 * sum / StaticMarginReferenceData.BASIC_FINNER_RANGE.length;
		TestLog.println("Basic Finner CNa at range yaw model/data:" + rows + String.format(" MAPE %.1f%%", mape));
		assertTrue(mape <= 6.0, String.format("Basic Finner CNa at range yaw MAPE %.1f%%:%s", mape, rows));
		assertTrue(worstHigh <= 0.09, String.format("Basic Finner CNa at range yaw, M > 1.5:%s", rows));
	}

	/**
	 * Transonic single shots (ADA636861). The cubic bridge from Diederich's M 0.9 value ends where
	 * the fin section's transonic similarity parameter (M^2 - 1) / (t/c)^(2/3) reaches 2 (M 1.17
	 * here; NACA Report 1253), and the Busemann thickness lift of the wedge section is faded in
	 * from its shock attachment (M 1.12) to M 1.5 (FinSetCalc.thicknessLiftWeight). Measured:
	 * -8.0 % and -4.0 % at M 1.056-1.058, +3.3 % at M 1.116, +2.3 % at M 1.254, +13.2 % and
	 * +9.9 % at M 1.33-1.38 (the bridge onto M 1.5 gave -17.4, -13.9, -10.3, -5.7, +9.0 and
	 * +7.8 %). The M 1.38 shot grew to 10 deg of yaw (a Magnus instability, ADA636861 section 7).
	 * Gate 15 % per shot (was 25 % for the bridge onto M 1.5).
	 */
	@Test
	void basicFinnerTransonicNormalForceSlopeResidual() {
		Rocket rocket = SupersonicTestRockets.makeBasicFinner();
		StringBuilder rows = new StringBuilder();
		ValidationLedger.begin("basic-finner-cna-transonic");
		for (double[] r : StaticMarginReferenceData.BASIC_FINNER_TRANSONIC_SHOTS) {
			double cna = StaticMarginReferenceData.evaluate(rocket, r[0], 0.0)[0];
			ValidationLedger.point("basic-finner-cna-transonic", "M " + r[0], cna, r[1]);
			double err = 100 * (cna - r[1]) / r[1];
			rows.append(String.format(" M%.3f %.2f/%.2f (%+.1f%%)", r[0], cna, r[1], err));
			assertTrue(Math.abs(err) <= 15.0, String.format("Basic Finner transonic CNa:%s", rows));
		}
		TestLog.println("Basic Finner transonic CNa model/data:" + rows);
	}
}
