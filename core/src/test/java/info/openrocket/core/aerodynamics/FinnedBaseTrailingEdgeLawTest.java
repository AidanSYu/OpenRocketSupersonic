package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import com.google.inject.Guice;
import com.google.inject.Injector;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.startup.Application;

/**
 * The supersonic trailing-edge law for the base drag of a finned body
 * ({@link BarrowmanDragCalculator#FINNED_BASE_TE_K}) against Love, "The Base Pressure at
 * Supersonic Speeds on Two-Dimensional Airfoils and Bodies of Revolution (With and Without Fins)
 * Having Turbulent Boundary Layers", NACA RM L53C02 (1953).
 * <ul>
 * <li>Fig. 33 (p. 63): base pressure coefficient of an ogive-cylinder with four unswept
 * circular-arc fins, trailing edges at the base (x/c = 0), versus fin thickness ratio: M 1.50:
 * -0.193 (no fins), -0.270 (5 %), -0.325 (10 %); M 2.00: -0.150, -0.185, -0.211; M 2.41: -0.122,
 * -0.165 (10 %).</li>
 * <li>Fig. 34 (p. 63): the NACA RM-10 with and without its four 60-deg swept fins (5 % thick
 * streamwise): -0.113 / -0.092 at M 1.49, -0.106 / -0.093 at M 1.98.</li>
 * </ul>
 * The fins' share is the decrement dCp_b = Cp_b(fins) - Cp_b(no fins).
 */
public class FinnedBaseTrailingEdgeLawTest {

	@BeforeAll
	static void setup() {
		Injector injector = Guice.createInjector(new ServicesForTesting(), new PluginModule());
		Application.setInjector(injector);
	}

	/** Four rectangular (unswept) circular-arc fins of the given thickness ratio. */
	static TrapezoidFinSet loveFins(double thicknessRatio) {
		double chord = 0.05;
		TrapezoidFinSet fins = new TrapezoidFinSet(4, chord, chord, 0, 0.09);
		fins.setCrossSection(FinSet.CrossSection.AIRFOIL);
		fins.setThickness(thicknessRatio * chord);
		return fins;
	}

	static double decrement(FinSet fins, double mach) {
		double[][] terms = { BarrowmanDragCalculator.trailingEdgeTerms(fins) };
		return BarrowmanDragCalculator.FINNED_BASE_TE_K * BarrowmanDragCalculator.trailingEdgeExpansion(terms, mach)
				/ (mach * mach - 1);
	}

	@ParameterizedTest(name = "Love Fig. 33 M={0} t/c={1}")
	@CsvSource({
			"1.50, 0.05, 0.193, 0.270",
			"1.50, 0.10, 0.193, 0.325",
			"2.00, 0.05, 0.150, 0.185",
			"2.00, 0.10, 0.150, 0.211",
			"2.41, 0.10, 0.122, 0.165",
	})
	void unsweptCircularArcFins(double mach, double thicknessRatio, double noFins, double withFins) {
		assertEquals(withFins - noFins, decrement(loveFins(thicknessRatio), mach), 0.010);
	}

	/** RM-10: untapered fins swept 60 deg, 10 % thick normal to the leading edge (5 % streamwise). */
	@Test
	void sweptRm10Fins() {
		double chord = 0.4607; // 18.14 in streamwise
		double span = 0.3319;
		TrapezoidFinSet fins = new TrapezoidFinSet(4, chord, chord, span * Math.tan(Math.toRadians(60)), span);
		fins.setCrossSection(FinSet.CrossSection.AIRFOIL);
		fins.setThickness(0.05 * chord);
		assertEquals(0.113 - 0.092, decrement(fins, 1.49), 0.006);
		assertEquals(0.106 - 0.093, decrement(fins, 1.98), 0.006);
	}

	/**
	 * A blunt trailing edge turns the flow to its two-dimensional base pressure: the turn is
	 * -Cp_b beta / 2 of {@link TwoDimensionalBaseDrag}, the same for a square section and a zero-length
	 * bevel, and held at the largest measured angle.
	 */
	@Test
	void bluntTrailingEdgeTurnsToTheTwoDimensionalBasePressure() {
		TrapezoidFinSet square = loveFins(0.05);
		square.setCrossSection(FinSet.CrossSection.SQUARE);
		TrapezoidFinSet blunt = loveFins(0.05);
		blunt.setCrossSection(FinSet.CrossSection.HEXAGONAL);
		blunt.setTrailingEdgeBevelLength(0);
		for (double m : new double[] { 1.5, 2.0, 3.0 }) {
			double expected = Math.min(TwoDimensionalBaseDrag.referenceCurve(m) * Math.sqrt(m * m - 1) / 2,
					BarrowmanDragCalculator.FINNED_BASE_TE_MAX_ANGLE);
			assertEquals(expected, BarrowmanDragCalculator.trailingEdgeAngle(
					BarrowmanDragCalculator.trailingEdgeTerms(square), m), 1e-12);
			assertEquals(expected, BarrowmanDragCalculator.trailingEdgeAngle(
					BarrowmanDragCalculator.trailingEdgeTerms(blunt), m), 1e-12);
		}
	}
}
