package info.openrocket.core.models.atmosphere;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Pressure between and beyond the levels of an {@link AtmosphericSounding}.
 */
public class AtmosphericSoundingInterpolationTest {

	@Test
	void pressureInterpolatedLogLinearly() {
		AtmosphericSounding s = new AtmosphericSounding(
				new double[] { 0, 10000 }, new double[] { 300, 200 }, new double[] { 100000, 20000 }, "t");
		// geometric mean at the midpoint, not the arithmetic 60000
		assertEquals(Math.sqrt(100000.0 * 20000.0), s.getPressure(5000), 1e-6);
		assertEquals(100000, s.getPressure(0), 1e-9);
		assertEquals(20000, s.getPressure(10000), 1e-6);
	}

	@Test
	void logLinearInterpolationTracksTheStandardAtmosphere() {
		// 10 km levels: log-linear interpolation stays within 5 % of the ISA model
		// (exact in the isothermal layers); linear interpolation was off by ~18 %
		// at 5 km
		ExtendedISAModel isa = new ExtendedISAModel();
		double[] alts = { 0, 10000, 20000, 30000, 40000 };
		double[] temps = new double[alts.length];
		double[] press = new double[alts.length];
		for (int i = 0; i < alts.length; i++) {
			temps[i] = isa.getConditions(alts[i]).getTemperature();
			press[i] = isa.getConditions(alts[i]).getPressure();
		}
		AtmosphericSounding s = new AtmosphericSounding(alts, temps, press, "coarse ISA");
		for (double h = 0; h <= 40000; h += 1000) {
			double ref = isa.getConditions(h).getPressure();
			assertEquals(ref, s.getPressure(h), 0.05 * ref, "h=" + h);
		}
	}

	@Test
	void hydrostaticAboveTopLevel() {
		AtmosphericSounding s = new AtmosphericSounding(
				new double[] { 0, 10000 }, new double[] { 288, 223 }, new double[] { 101325, 26499 }, "t");
		double dh = 5000;
		double expected = 26499 * Math.exp(-9.80665 * dh / (287.053 * 223));
		assertEquals(expected, s.getPressure(10000 + dh), 1e-6 * expected);
		assertTrue(s.getPressure(40000) < s.getPressure(20000), "pressure keeps falling above the data");
		assertEquals(223, s.getTemperature(40000), 0);
		// continuous at the top level
		assertEquals(s.getPressure(10000 - 1e-6), s.getPressure(10000 + 1e-6), 1e-3);
	}
}
