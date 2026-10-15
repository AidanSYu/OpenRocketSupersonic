package info.openrocket.core.compare;

import java.util.ArrayList;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.logging.Warning;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.masscalc.MassCalculator;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.FreeformFinSet;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.CoordinateIF;

/**
 * OpenRocket Plus side of the aerodynamic fuzz harness ({@link FuzzCampaignTest}): every API the
 * fuzz campaign uses whose type or existence differs between OpenRocket Plus and stock
 * OpenRocket. The stock-OpenRocket file of the same name has identical signatures.
 */
public final class FuzzCompat {

	private FuzzCompat() {
	}

	/** OpenRocket Plus reports a pitch-damping derivative Cmq for every evaluation. */
	public static final boolean HAS_CMQ = true;

	/** OpenRocket Plus flags output sanitising with Warning.FORCE_COEFFICIENT_CLAMPED. */
	public static final boolean HAS_CLAMP_WARNING = true;

	/**
	 * Sets the cross-section drawn from OpenRocket Plus's list
	 * ({@link FuzzRandomRocketFactory#CROSS_SECTIONS}); returns a description of the substitution
	 * made, or null when the drawn value was applied as is.
	 */
	public static String setCrossSection(FinSet fins, String name) {
		fins.setCrossSection(FinSet.CrossSection.valueOf(name));
		return null;
	}

	/** Sets the leading-edge bevel length; returns a substitution description or null. */
	public static String setLeadingEdgeBevel(FinSet fins, double length) {
		fins.setLeadingEdgeBevelLength(length);
		return null;
	}

	/** Sets the freeform fin points (x, y pairs); returns the point list as the campaign logs it. */
	public static String setFreeformPoints(FreeformFinSet ff, double[][] xy) {
		ArrayList<CoordinateIF> pts = new ArrayList<>();
		for (double[] p : xy) {
			pts.add(new Coordinate(p[0], p[1]));
		}
		ff.setPoints(pts);
		return pts.toString();
	}

	/** Launch CG of the configuration (opaque: the coordinate type differs between the programs). */
	public static Object launchCG(FlightConfiguration config) {
		return MassCalculator.calculateLaunch(config).getCM();
	}

	public static void setPitchCenter(FlightConditions c, Object cg) {
		c.setPitchCenter((CoordinateIF) cg);
	}

	public static double cpX(AerodynamicForces f) {
		return f.getCP().getX();
	}

	public static double cpWeight(AerodynamicForces f) {
		return f.getCP().getWeight();
	}

	public static double cmq(AerodynamicForces f) {
		return f.getCmq();
	}

	public static boolean clamped(WarningSet w) {
		return w.contains(Warning.FORCE_COEFFICIENT_CLAMPED);
	}
}
