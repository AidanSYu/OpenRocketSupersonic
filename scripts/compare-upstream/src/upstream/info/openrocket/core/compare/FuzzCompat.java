package info.openrocket.core.compare;

import java.util.ArrayList;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.masscalc.MassCalculator;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.FreeformFinSet;
import info.openrocket.core.util.Coordinate;

/**
 * Stock-OpenRocket side of the aerodynamic fuzz harness ({@link FuzzCampaignTest}); only stock
 * OpenRocket 24.12 API is used. Same signatures as the OpenRocket Plus file of the same name.
 *
 * <p>Differences mapped here:
 * <ul>
 * <li>Fin cross-section HEXAGONAL (OpenRocket Plus only) becomes AIRFOIL, stock's only section with
 * a sharp trailing edge (stock treats ROUNDED and AIRFOIL leading edges alike); the
 * leading-edge bevel (OpenRocket Plus only) is dropped. Both are recorded per rocket.</li>
 * <li>Stock has no pitch-damping derivative: its damping moment is an ad-hoc, Mach-independent
 * geometric multiplier times (pitch rate / V)^2, zero at zero pitch rate, so there is no Cmq to
 * report; {@link #cmq} returns 0 and the Cmq checks are not applicable.</li>
 * <li>Stock has no output sanitiser and no FORCE_COEFFICIENT_CLAMPED warning: non-finite
 * coefficients reach the caller unchanged; {@link #clamped} is always false.</li>
 * </ul>
 */
public final class FuzzCompat {

	private FuzzCompat() {
	}

	public static final boolean HAS_CMQ = false;

	public static final boolean HAS_CLAMP_WARNING = false;

	public static String setCrossSection(FinSet fins, String name) {
		if ("HEXAGONAL".equals(name)) {
			fins.setCrossSection(FinSet.CrossSection.AIRFOIL);
			return "HEXAGONAL->AIRFOIL";
		}
		fins.setCrossSection(FinSet.CrossSection.valueOf(name));
		return null;
	}

	public static String setLeadingEdgeBevel(FinSet fins, double length) {
		return "bevel-dropped";
	}

	public static String setFreeformPoints(FreeformFinSet ff, double[][] xy) {
		ArrayList<Coordinate> pts = new ArrayList<>();
		for (double[] p : xy) {
			pts.add(new Coordinate(p[0], p[1]));
		}
		ff.setPoints(pts);
		return pts.toString();
	}

	public static Object launchCG(FlightConfiguration config) {
		return MassCalculator.calculateLaunch(config).getCM();
	}

	public static void setPitchCenter(FlightConditions c, Object cg) {
		c.setPitchCenter((Coordinate) cg);
	}

	public static double cpX(AerodynamicForces f) {
		return f.getCP().x;
	}

	public static double cpWeight(AerodynamicForces f) {
		return f.getCP().weight;
	}

	public static double cmq(AerodynamicForces f) {
		return 0;
	}

	public static boolean clamped(WarningSet w) {
		return false;
	}
}
