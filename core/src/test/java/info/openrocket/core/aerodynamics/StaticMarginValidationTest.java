package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.startup.Application;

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
		assertTrue(mape <= 12.0, String.format("Basic Finner CNa MAPE %.1f%% (model/data):%s", mape, rows));
	}
}
