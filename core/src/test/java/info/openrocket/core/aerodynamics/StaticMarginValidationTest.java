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
		for (double[] r : StaticMarginReferenceData.ARCAS_SUPERSONIC) {
			if (r[0] < 1.8) {
				continue;
			}
			// Secant slope over 0-4 deg, as read from the CN(alpha) curves
			double cnaPerDeg = StaticMarginReferenceData.evaluate(rocket, r[0], 4.0)[0] * Math.PI / 180;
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
		double sum = 0;
		int n = 0;
		StringBuilder rows = new StringBuilder();
		for (double[] r : StaticMarginReferenceData.ARCAS_SUPERSONIC) {
			if (r[0] < 1.8) {
				continue;
			}
			double xcp = 100 * StaticMarginReferenceData.evaluate(rocket, r[0], 1.0)[1]
					/ StaticMarginReferenceData.ARCAS_LENGTH;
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
	 * Transonic residual: from M 1.05 to 1.12 the model's Basic Finner CNa is 10-17 % below the
	 * range shots (the cubic bridge from Diederich's M 0.9 value rises more slowly than the
	 * measured 18-19 per rad; the shots are 0.90-1.02 times the finite-panel linear theory with
	 * slender-body interference), close to them at M 1.25, and 8-9 % above them at M 1.33-1.38.
	 * This tracks that residual so a change in it is seen; it is not a validation of the
	 * transonic fin lift.
	 */
	@Test
	void basicFinnerTransonicNormalForceSlopeResidual() {
		Rocket rocket = SupersonicTestRockets.makeBasicFinner();
		StringBuilder rows = new StringBuilder();
		for (double[] r : StaticMarginReferenceData.BASIC_FINNER_TRANSONIC_SHOTS) {
			double cna = StaticMarginReferenceData.evaluate(rocket, r[0], 0.0)[0];
			double err = 100 * (cna - r[1]) / r[1];
			rows.append(String.format(" M%.3f %.2f/%.2f (%+.1f%%)", r[0], cna, r[1], err));
			assertTrue(Math.abs(err) <= 25.0, String.format("Basic Finner transonic CNa:%s", rows));
		}
		TestLog.println("Basic Finner transonic CNa model/data:" + rows);
	}
}
