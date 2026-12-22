package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.aerodynamics.barrowman.FinSetCalc;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.ValidationLedger;

/**
 * Two-dimensional (fin trailing-edge) base drag, {@link TwoDimensionalBaseDrag}, against the
 * sources it is built from and against data it was not built from.
 * <p>
 * The whole-vehicle check, finned-projectile range data with blunt trailing-edge fins, is the
 * Basic Finner of {@link BasicFinnerDragBenchmarkTest} (ADA636861: single-wedge fins with a
 * 0.08-cal blunt base; none of the constants here were taken from it).
 */
public class TwoDimensionalBaseDragTest {

	@BeforeAll
	static void setup() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		Injector injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	@AfterEach
	void resetAblation() {
		AblationConfig.reset();
	}

	private static double vacuum(double mach) {
		return 2.0 / (1.4 * mach * mach);
	}

	/**
	 * Chapman, Wimbrow &amp; Kester, NACA Report 1109 (1952), Fig. 8: base pressure ratio
	 * pb/p_inf of the twelve blunt-trailing-edge wings of the thickness group with a tripped
	 * (turbulent) boundary layer, against X = c / (h Re^(1/5)). Values read from the faired
	 * lines: (a) M 1.5, Re 1.7 x 10^6, about 0.50 throughout and 0.53 at X = 4.6; (b) M 2.0,
	 * Re 1.7 x 10^6, 0.358 at X = 0.4 rising linearly to 0.46 at X = 4.7; (c) M 3.1,
	 * Re 2.6 x 10^6, 0.186 at X = 0.4 rising linearly to 0.433 at X = 4.4. Compared as base
	 * drag coefficients (1 - pb/p_inf) 2 / (gamma M^2), within 5%. The X slope of the law was
	 * derived from these three lines; its thin-layer level comes from Chapman's RM A51J25 Fig. 7.
	 */
	@ParameterizedTest(name = "Report 1109 Fig. 8: M={0}, X={1}, pb/p={2}")
	@CsvSource({
			"1.5, 0.5, 0.502",
			"1.5, 2.0, 0.490",
			"1.5, 4.0, 0.520",
			"2.0, 0.5, 0.360",
			"2.0, 2.0, 0.396",
			"2.0, 4.0, 0.443",
			"3.1, 0.5, 0.192",
			"3.1, 2.0, 0.285",
			"3.1, 4.0, 0.408",
	})
	void reproducesReport1109BoundaryLayerCorrelation(double mach, double x, double pbRatio) {
		double expected = (1.0 - pbRatio) * vacuum(mach);
		double actual = TwoDimensionalBaseDrag.baseDragCoefficient(mach, 0.1, x);
		ValidationLedger.point("planar-base-report1109", "M " + mach + " X " + x, actual, expected);
		assertEquals(expected, actual, 0.05 * expected,
				String.format("M=%.1f X=%.1f: -Cpb %.4f vs Report 1109 %.4f", mach, x, actual, expected));
	}

	/**
	 * Morrow &amp; Katz, NACA TN 3548 (1955), Fig. 6: base pressure of a blunt-trailing-edge
	 * (6% slab) wing of aspect ratio 2.7 measured in rocket-model free flight, faired curve.
	 * Above M 1.2 the law uses Chapman's wind-tunnel correlation (RM A51J25 Fig. 7), not this
	 * curve; the flight slab has c/h = 16.7 and R_c = 7-9 x 10^6 here (Fig. 5), so
	 * X = 16.7 / R_c^(1/5) = 0.70. Within 5%.
	 */
	@ParameterizedTest(name = "TN 3548 flight: M={0}, -Cpb={1}")
	@CsvSource({
			"1.30, 0.402",
			"1.40, 0.361",
			"1.50, 0.325",
			"1.60, 0.301",
	})
	void reproducesMorrowKatzFlightAboveTheTableJoin(double mach, double cpb) {
		double x = 16.7 / Math.pow(8.0e6, 0.2);
		double actual = TwoDimensionalBaseDrag.baseDragCoefficient(mach, Double.NaN, x);
		ValidationLedger.point("planar-base-tn3548", "M " + mach, actual, cpb);
		assertEquals(cpb, actual, 0.05 * cpb,
				String.format("M=%.2f: -Cpb %.4f vs TN 3548 %.4f", mach, actual, cpb));
	}

	/**
	 * Below M 1.2 the thin-layer reference is the TN 3548 faired curve itself (nodes M 0.625,
	 * 0.7, 0.8, 0.9, 0.95, 1.0, 1.05, 1.1, 1.2); a thin layer (no C_fB) returns it exactly.
	 */
	@ParameterizedTest(name = "TN 3548 node: M={0}, -Cpb={1}")
	@CsvSource({
			"0.625, 0.546", "0.80, 0.574", "0.95, 0.593", "1.00, 0.769", "1.10, 0.593", "1.20, 0.475",
	})
	void thinLayerReferenceIsTheFlightCurve(double mach, double cpb) {
		assertEquals(cpb, TwoDimensionalBaseDrag.baseDragCoefficient(mach, 0.0, Double.NaN), 1e-12);
	}

	/**
	 * Love, NACA RM L53C02 (1953), Fig. 5: the experimental compilation of his reference 29
	 * (Goin, NACA RM L52D21, Langley 9- by 12-inch tunnel blunt-trailing-edge wings), the hatched
	 * band, read at its middle. Chapman's correlation includes some of the same Langley points,
	 * so this is a consistency check against a second compilation rather than fully independent
	 * data. Within 8%.
	 */
	@ParameterizedTest(name = "Love Fig. 5 ref. 29 band: M={0}, -Cpb={1}")
	@CsvSource({
			"1.4, 0.370",
			"1.6, 0.312",
			"1.8, 0.268",
			"2.0, 0.227",
			"2.2, 0.199",
			"2.5, 0.163",
			"2.8, 0.132",
			"3.0, 0.119",
	})
	void agreesWithLoveCompilation(double mach, double cpb) {
		double actual = TwoDimensionalBaseDrag.baseDragCoefficient(mach, 0.1, 1.0);
		ValidationLedger.point("planar-base-love-fig5", "M " + mach, actual, cpb);
		assertEquals(cpb, actual, 0.08 * cpb,
				String.format("M=%.1f: -Cpb %.4f vs Love Fig. 5 %.4f", mach, actual, cpb));
	}

	/**
	 * Hoerner, "Fluid-Dynamic Drag" (1965), Eq. 3-39: C_DB = 0.135 / C_fB^(1/3) for blunt
	 * trailing edges with a vortex street (Fig. 3-39), the subsonic law below the TN 3548
	 * plateau level, which caps it.
	 */
	@ParameterizedTest(name = "Hoerner Eq. 3-39: C_fB={0}")
	@CsvSource({ "0.08", "0.1", "0.2", "0.3", "0.5" })
	void subsonicIsHoernerEquation39(double cfB) {
		double expected = Math.min(0.135 / Math.cbrt(cfB), 0.546);
		assertEquals(expected, TwoDimensionalBaseDrag.baseDragCoefficient(0.3, cfB, 2.0), 1e-12);
		assertEquals(expected, TwoDimensionalBaseDrag.baseDragCoefficient(0.6, cfB, 2.0), 1e-12);
	}

	/**
	 * At low supersonic Mach numbers a planar base carries two to three times the base drag of
	 * a body of revolution (Chapman RM A51J25 p. 17: over two times at M 1.2), and at high Mach
	 * numbers the two approach each other and the vacuum.
	 */
	@Test
	void exceedsTheAxisymmetricBaseAtLowSupersonicMach() {
		for (double m : new double[] { 1.2, 1.5, 2.0 }) {
			double planar = TwoDimensionalBaseDrag.baseDragCoefficient(m, 0.1, 1.0);
			double axi = BarrowmanDragCalculator.calculateBaseCD(m);
			assertTrue(planar > (m < 2 ? 1.6 : 1.4) * axi, String.format("M=%.1f planar %.3f axi %.3f", m, planar, axi));
		}
	}

	/**
	 * Bounded by zero and the vacuum limit, continuous (no step above 1% of the local value per
	 * 0.001 Mach outside the sonic peak), and non-increasing above M 1.3, for thin and thick
	 * boundary layers.
	 */
	@Test
	void boundedContinuousAndMonotoneSupersonic() {
		double[][] layers = { { 0.0, Double.NaN }, { 0.1, 0.5 }, { 0.3, 3.0 }, { 1.0, 10.0 } };
		for (double[] bl : layers) {
			double prev = TwoDimensionalBaseDrag.baseDragCoefficient(0.05, bl[0], bl[1]);
			for (double m = 0.051; m <= 8.0; m += 0.001) {
				double cd = TwoDimensionalBaseDrag.baseDragCoefficient(m, bl[0], bl[1]);
				assertTrue(cd >= 0 && cd <= vacuum(m), String.format("M=%.3f cd=%.4f", m, cd));
				assertTrue(Math.abs(cd - prev) <= 0.012 * Math.max(cd, prev) + 1e-12,
						String.format("step at M=%.3f: %.5f -> %.5f (cfB=%.2f)", m, prev, cd, bl[0]));
				if (m > 1.3) {
					assertTrue(cd <= prev + 1e-12, String.format("rise at M=%.3f (cfB=%.2f)", m, bl[0]));
				}
				prev = cd;
			}
		}
	}

	private static TrapezoidFinSet finnedRocket(FinSet.CrossSection section, double thickness) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 0.3, 0.05);
		stage.addChild(nose);
		BodyTube body = new BodyTube(1.0, 0.05, 0.002);
		stage.addChild(body);
		TrapezoidFinSet fins = new TrapezoidFinSet(3, 0.15, 0.08, 0.06, 0.1);
		fins.setCrossSection(section);
		fins.setThickness(thickness);
		fins.setAxialMethod(AxialMethod.BOTTOM);
		body.addChild(fins);
		rocket.enableEvents();
		return fins;
	}

	private static double finBase(TrapezoidFinSet fins, double mach, double frictionCD) {
		FlightConditions conditions = new FlightConditions(fins.getRocket().getSelectedConfiguration());
		conditions.setMach(mach);
		return new FinSetCalc(fins).calculateComponentBaseCD(conditions, 0.2, frictionCD, new WarningSet());
	}

	/**
	 * A SQUARE fin is charged the two-dimensional coefficient on span x t, a ROUNDED fin on half
	 * of it with the boundary layer of its full thickness, and a sharp AIRFOIL nothing; with the
	 * knob off the axisymmetric coefficient passed in is charged as before.
	 */
	@Test
	void finTrailingEdgeIsChargedAsATwoDimensionalBase() {
		double t = 0.005;
		TrapezoidFinSet square = finnedRocket(FinSet.CrossSection.SQUARE, t);
		TrapezoidFinSet rounded = finnedRocket(FinSet.CrossSection.ROUNDED, t);
		TrapezoidFinSet airfoil = finnedRocket(FinSet.CrossSection.AIRFOIL, t);
		FlightConditions c = new FlightConditions(square.getRocket().getSelectedConfiguration());
		double sRef = c.getRefArea();
		double friction = 0.004;
		for (double mach : new double[] { 0.5, 1.1, 2.0 }) {
			double sq = finBase(square, mach, friction);
			double ro = finBase(rounded, mach, friction);
			assertTrue(sq > 0);
			assertEquals(sq / 2, ro, 1e-12 * sq, "ROUNDED is half of SQUARE at M=" + mach);
			assertEquals(0.0, finBase(airfoil, mach, friction), 0.0);
		}
		// M 2: c/h and Re enter only through X; check the coefficient against the law directly.
		double cd2 = finBase(square, 2.0, friction) * sRef / (square.getSpan() * t);
		assertTrue(cd2 > 0.19 && cd2 < 0.24, "M 2 square-fin -Cpb " + cd2);

		AblationConfig.twoDimensionalFinBaseDrag = false;
		double legacy = finBase(square, 2.0, friction);
		assertEquals(0.2 * square.getSpan() * t / sRef, legacy, 1e-15);
	}
}
