package info.openrocket.core.simulation;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Verification of the skin conduction solver of {@link SkinTemperatureModel} against the
 * closed-form solutions of transient conduction with a convective surface.
 */
public class SkinTemperatureModelTest {

	/**
	 * Semi-infinite solid suddenly exposed to convection h at T_inf (Carslaw &amp; Jaeger, "Conduction
	 * of Heat in Solids", 2nd ed., Sec. 2.7, Eq. 2.7(9) at x = 0; Incropera &amp; DeWitt Eq. 5.60):
	 * (T_s - T_i) / (T_inf - T_i) = 1 - exp(beta^2) erfc(beta), beta = h sqrt(alpha t) / k. A 10 mm
	 * laminate is semi-infinite while the penetration depth sqrt(alpha t) stays well inside it.
	 */
	@Test
	void laminateSurfaceFollowsSemiInfiniteSolution() {
		double k = SkinTemperatureModel.LAMINATE_CONDUCTIVITY;
		double rho = SkinTemperatureModel.LAMINATE_DENSITY;
		double c = SkinTemperatureModel.LAMINATE_SPECIFIC_HEAT;
		double alpha = k / (rho * c);
		double h = 100;
		double ti = 290, tinf = 590;
		SkinTemperatureModel.Slab skin = new SkinTemperatureModel.Slab(k, rho, c, 0.010, ti);
		double dt = 0.05;
		double t = 0;
		for (double check : new double[] { 10, 30, 60 }) {
			while (t < check - 1e-9) {
				skin.advanceFixed(dt, h, tinf);
				t += dt;
			}
			double beta = h * Math.sqrt(alpha * t) / k;
			double expected = 1 - Math.exp(beta * beta) * erfc(beta);
			double actual = (skin.getSurfaceTemperature() - ti) / (tinf - ti);
			assertEquals(expected, actual, 0.03, "t = " + t);
		}
	}

	/**
	 * A thin aluminium skin has a Biot number h delta / k of order 1e-5, so it heats as a lumped
	 * capacity: T = T_inf - (T_inf - T_i) exp(-h t / (rho c delta)) (Incropera &amp; DeWitt Eq. 5.6).
	 */
	@Test
	void thinMetalSkinIsLumped() {
		double rho = 2770, c = SkinTemperatureModel.ALUMINIUM_SPECIFIC_HEAT, delta = 0.0015, h = 300;
		SkinTemperatureModel.Slab skin = new SkinTemperatureModel.Slab(SkinTemperatureModel.ALUMINIUM_CONDUCTIVITY, rho, c,
				delta, 250);
		double t = 0;
		while (t < 20 - 1e-9) {
			skin.advanceFixed(0.01, h, 600);
			t += 0.01;
		}
		double expected = 600 - 350 * Math.exp(-h * t / (rho * c * delta));
		assertEquals(expected, skin.getSurfaceTemperature(), 1.0);
	}

	/** With no heating the skin stays at its initial temperature; heating never overshoots T_aw. */
	@Test
	void boundedByRecoveryTemperature() {
		SkinTemperatureModel.Slab skin = new SkinTemperatureModel.Slab(0.35, 1850, 1100, 0.002, 280);
		skin.advanceFixed(1.0, 0, 900);
		assertEquals(280, skin.getSurfaceTemperature(), 1e-9);
		for (int i = 0; i < 2000; i++) {
			skin.advanceFixed(0.5, 2000, 900);
			assertTrue(skin.getSurfaceTemperature() <= 900 + 1e-9);
		}
		assertEquals(900, skin.getSurfaceTemperature(), 0.5);
	}

	/** Complementary error function, Abramowitz &amp; Stegun 7.1.26 (|error| &lt; 1.5e-7). */
	static double erfc(double x) {
		double t = 1 / (1 + 0.3275911 * x);
		double poly = t * (0.254829592 + t * (-0.284496736 + t * (1.421413741 + t * (-1.453152027 + t * 1.061405429))));
		return poly * Math.exp(-x * x);
	}
}
