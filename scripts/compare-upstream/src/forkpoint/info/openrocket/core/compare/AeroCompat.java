package info.openrocket.core.compare;

import java.util.List;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.NoseCone;

/**
 * Stock-OpenRocket side of the aerodynamic benchmark harness (stock API only). Where the
 * OpenRocket Plus test states a fin section stock OpenRocket cannot represent (HEXAGONAL,
 * bevel lengths, trailing-edge thickness, leading-edge radius), every stock cross-section is
 * run (SQUARE, ROUNDED, AIRFOIL) with the same maximum thickness; the best-scoring one is the
 * stock headline and the others are reported beside it.
 */
public final class AeroCompat {

	private AeroCompat() {
	}

	/** "native" when stock can represent the section as stated, else all three stock sections. */
	public static List<String> finOptions(FinSection section) {
		if (section.needsOrpFeatures()) {
			return List.of("SQUARE", "ROUNDED", "AIRFOIL");
		}
		return List.of("native");
	}

	public static void applyFin(FinSet fins, FinSection s, String option) {
		String kind = "native".equals(option) ? s.kind : option;
		fins.setCrossSection(FinSet.CrossSection.valueOf(kind));
		fins.setThickness(s.thickness);
	}

	/** Stock OpenRocket has no nose-tip bluntness input: the nose stays sharp. */
	public static String bluntTip(NoseCone nose, double radius) {
		return "blunt tip not available in stock (sharp tip)";
	}

	/**
	 * Stock OpenRocket has no forced-turbulence input; its friction is the turbulent Schlichting
	 * correlation for every non-perfect finish anyway.
	 */
	public static String forceTurbulent(FlightConditions fc) {
		return "forced turbulence not available in stock (turbulent correlation by default)";
	}

	/** Not available in stock: stock has no linear pitch-damping derivative (see report). */
	public static double pitchDampingSum(AerodynamicForces f) {
		return Double.NaN;
	}

	/**
	 * Stock OpenRocket has no laminar base-drag model: its base drag does not depend on the
	 * boundary-layer state, so its prediction for laminar data is its one base-drag function.
	 */
	public static double laminarBaseCD(double mach, double reL) {
		return BarrowmanCalculator.calculateBaseCD(mach);
	}

	public static String laminarBaseNote() {
		return "stock has no laminar base model; BarrowmanCalculator.calculateBaseCD (BL-independent)";
	}

	/** Centre of pressure x of the forces (CoordinateIF accessor at the fork point). */
	public static double cpX(AerodynamicForces f) {
		return f.getCP().getX();
	}

	/** CNa: the weight of the centre of pressure. */
	public static double cpWeight(AerodynamicForces f) {
		return f.getCP().getWeight();
	}
}
