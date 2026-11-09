package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.ValidationLedger;

/**
 * Van Driest II skin friction on a wall colder than the recovery temperature, against the
 * free-flight measurements of Sommer &amp; Short, "Free-Flight Measurements of Turbulent-Boundary-Layer
 * Skin Friction in the Presence of Severe Aerodynamic Heating at Mach Numbers from 2.8 to 7.0",
 * NACA TN 3391 (1955), Table II (p. 32).
 * <p>
 * Gun-launched hollow cylinders with tripped turbulent boundary layers flew with the wall near
 * room temperature (initial T_w about 530 deg R, 294 K) while the recovery temperature was
 * 1300-3200 deg R, i.e. T_w/T_aw of 0.2-0.45. Table II gives the measured average skin friction as
 * the ratio C_F/C_Fi to the incompressible value at the same Reynolds number; T_w/T_1 is the wall
 * to edge temperature ratio and R_c the Reynolds number of the turbulent run. The edge temperature
 * is taken as T_1 = 294 K / (T_w/T_1).
 * <p>
 * The wall-temperature Van Driest II value reproduces every ratio within 10 %, while the
 * adiabatic-wall value, which the friction model used for every flight before the skin
 * temperature was modelled, is 18-30 % low: the measured ratios are "approximately 35 percent
 * higher than zero-heat-transfer wind-tunnel data" (TN 3391 Summary). The two rows at
 * M 6.9-7.0 give C_F/C_Fi as ranges and are omitted.
 */
public class SkinFrictionWallTemperatureTest {

	@ParameterizedTest(name = "TN 3391 M1={0}: CF/CFi={3}")
	@CsvSource({
			// M1, Tw/T1, Rc, CF/CFi measured
			"2.81, 1.03, 3.00e6, 0.867",
			"3.82, 1.05, 4.07e6, 0.730",
			"5.63, 1.29, 4.71e6, 0.562",
			"3.78, 1.05, 4.94e6, 0.694",
			"3.67, 1.05, 3.78e6, 0.724",
	})
	void coldWallFrictionMatchesFreeFlight(double mach, double twOverT1, double re, double measured) {
		double tw = 294.0;
		double te = tw / twOverT1;
		double cfi = karmanSchoenherr(re);
		double cold = BarrowmanDragCalculator.vanDriestIICf(mach, re, te, tw) / cfi;
		double adiabatic = BarrowmanDragCalculator.vanDriestIICf(mach, re, te) / cfi;
		TestLog.printf("TN 3391 M=%.2f: measured %.3f, VD-II at T_w %.3f, adiabatic %.3f%n", mach, measured, cold,
				adiabatic);
		ValidationLedger.point("tn3391-cold-wall-friction", "M " + mach, cold, measured);
		assertEquals(measured, cold, 0.10 * measured);
		assertTrue(adiabatic < 0.82 * measured, "adiabatic-wall friction should fall well short of the cold-wall data");
	}

	/** The wall-temperature form reduces to the adiabatic one at the recovery temperature. */
	@ParameterizedTest
	@CsvSource({ "1.5, 1e7, 250", "3.0, 1e8, 220", "4.5, 3e8, 230" })
	void recoveryTemperatureWallIsAdiabatic(double mach, double re, double te) {
		double taw = te * (1 + 0.88 * 0.2 * mach * mach);
		assertEquals(BarrowmanDragCalculator.vanDriestIICf(mach, re, te),
				BarrowmanDragCalculator.vanDriestIICf(mach, re, te, taw), 1e-12);
		assertEquals(BarrowmanDragCalculator.vanDriestIICf(mach, re, te),
				BarrowmanDragCalculator.vanDriestIICf(mach, re, te, Double.NaN), 0.0);
	}

	/** Karman-Schoenherr average C_F: 0.242 / sqrt(C_F) = log10(Re C_F) (Hopkins, NASA TN D-6945 Eq. 1). */
	static double karmanSchoenherr(double re) {
		double cf = 0.455 / Math.pow(Math.log10(re), 2.58);
		for (int i = 0; i < 60; i++) {
			double s = Math.sqrt(cf);
			double f = 0.242 / s - Math.log10(re * cf);
			double d = -0.121 / (cf * s) - 1 / (cf * Math.log(10));
			cf -= f / d;
		}
		return cf;
	}
}
