package info.openrocket.core.compare;

import java.util.List;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.ChapmanKorstBaseDrag;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.NoseCone;

/**
 * OpenRocket Plus side of the aerodynamic benchmark harness: applies exactly what OpenRocket
 * Plus's own benchmark tests apply (same setters, same order) and exposes the outputs only
 * OpenRocket Plus has.
 */
public final class AeroCompat {

	private AeroCompat() {
	}

	/** The fin-section options run for a section: OpenRocket Plus runs the section as stated. */
	public static List<String> finOptions(FinSection section) {
		return List.of("orp-exact");
	}

	/** Applies the section exactly as the OpenRocket Plus test does. */
	public static void applyFin(FinSet fins, FinSection s, String option) {
		fins.setCrossSection(FinSet.CrossSection.valueOf(s.kind));
		fins.setThickness(s.thickness);
		if (!Double.isNaN(s.leadingEdgeBevel)) {
			fins.setLeadingEdgeBevelLength(s.leadingEdgeBevel);
		}
		if (!Double.isNaN(s.trailingEdgeBevel)) {
			fins.setTrailingEdgeBevelLength(s.trailingEdgeBevel);
		}
		if (!Double.isNaN(s.trailingEdgeThickness)) {
			fins.setTrailingEdgeThickness(s.trailingEdgeThickness);
		}
		if (!Double.isNaN(s.leadingEdgeRadius)) {
			fins.setLeadingEdgeRadius(s.leadingEdgeRadius);
		}
	}

	/** Spherical nose-tip bluntness (NoseCone.setBluntTipRadius). */
	public static String bluntTip(NoseCone nose, double radius) {
		nose.setBluntTipRadius(radius);
		return "blunt tip " + radius + " m";
	}

	/** Forces a turbulent boundary layer (FlightConditions.setForceTurbulentBL). */
	public static String forceTurbulent(FlightConditions fc) {
		fc.setForceTurbulentBL(true);
		return "forced turbulent";
	}

	/** Pitch damping Cmq + Cm_alpha-dot (per q d / 2V), as OpenRocket Plus's benchmarks compare it. */
	public static double pitchDampingSum(AerodynamicForces f) {
		return f.getCmq() + f.getCmAlphaDot();
	}

	/** Laminar base-drag coefficient on the base area (ChapmanKorstBaseDrag), as ChapmanLaminarBaseDragTest uses it. */
	public static double laminarBaseCD(double mach, double reL) {
		return ChapmanKorstBaseDrag.laminarBaseDragCoefficient(mach, reL);
	}

	public static String laminarBaseNote() {
		return "ChapmanKorstBaseDrag.laminarBaseDragCoefficient";
	}

	/** Centre of pressure x of the forces (CoordinateIF accessor in OpenRocket Plus). */
	public static double cpX(AerodynamicForces f) {
		return f.getCP().getX();
	}

	/** CNa: the weight of the centre of pressure. */
	public static double cpWeight(AerodynamicForces f) {
		return f.getCP().getWeight();
	}
}
