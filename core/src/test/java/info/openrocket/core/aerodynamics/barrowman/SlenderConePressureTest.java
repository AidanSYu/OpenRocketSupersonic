package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Locale;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.models.atmosphere.ExtendedISAModel;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.util.BaseTestCase;

/**
 * Cone surface pressure for cones of a fraction of a degree. The Taylor-Maccoll root search
 * reported their shock detached or landed on the strong root, charging a 0.25 deg taper
 * (Nike-Deacon's 6.5-7.1 in steel section) with Cp = 1.25 at M 2 instead of about 2e-4.
 */
public class SlenderConePressureTest extends BaseTestCase {

	@Test
	void tinyConeAnglesFollowLinearTheory() {
		for (double mach : new double[] { 1.5, 2.0, 3.0, 4.0 }) {
			for (double deg : new double[] { 0.1, 0.25, 0.5, 1.0 }) {
				double angle = Math.toRadians(deg);
				double cp = SymmetricComponentCalc.calculateConeSurfaceCp(mach, angle);
				double linear = SymmetricComponentCalc.slenderConeCp(mach, angle);
				assertEquals(linear, cp, 0.1 * linear,
						String.format(Locale.US, "cone Cp at M %.1f, %.2f deg", mach, deg));
			}
		}
	}

	/** Linear theory agrees with Taylor-Maccoll where the root search is well conditioned. */
	@Test
	void linearTheoryMatchesTaylorMaccollAtTwoDegrees() {
		double angle = Math.toRadians(2.0);
		double cp = SymmetricComponentCalc.calculateConeSurfaceCp(2.0, angle);
		assertEquals(SymmetricComponentCalc.slenderConeCp(2.0, angle), cp, 0.05 * cp);
	}

	/** A 0.25 deg conical taper on a long body has negligible supersonic pressure drag. */
	@Test
	void slenderTaperPressureDrag() {
		Transition taper = new Transition();
		taper.setShapeType(Transition.Shape.CONICAL);
		taper.setForeRadiusAutomatic(false);
		taper.setAftRadiusAutomatic(false);
		taper.setForeRadius(0.08255);
		taper.setAftRadius(0.09017);
		taper.setLength(1.745);
		SymmetricComponentCalc calc = new SymmetricComponentCalc(taper);
		double annulus = Math.PI * (0.09017 * 0.09017 - 0.08255 * 0.08255);
		for (double mach : new double[] { 1.5, 2.0, 3.0, 4.0 }) {
			FlightConditions conditions = new FlightConditions(null);
			conditions.setRefLength(2 * 0.09017);
			conditions.setAtmosphericConditions(new ExtendedISAModel().getConditions(3000));
			conditions.setMach(mach);
			double cpAnnulus = calc.calculatePressureCD(conditions, 0, 0, new WarningSet())
					* conditions.getRefArea() / annulus;
			assertTrue(cpAnnulus < 0.01, String.format(Locale.US, "taper Cp at M %.1f = %.4f", mach, cpAnnulus));
		}
	}
}
