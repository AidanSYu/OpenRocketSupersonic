package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import info.openrocket.core.file.rasaero.RASAeroCommonConstants;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.ExternalComponent;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestLog;

/**
 * External sources for the laws that replace the corpus-sized constants of the 2026-10 audit (the
 * switches are in {@link AblationConfig}).
 * <ul>
 * <li>Finned-body base drag below M 1.3: Hart, NACA RM L52E06 (1952), Figs. 7-8, sting-free free
 * flights of the same fineness-11 ogive-cylinder without (configuration A) and with (configuration C)
 * four fins at the base: "Throughout the present test range [M 0.7 to 1.3] the stabilizing fins had
 * the effect of decreasing the base drag" (p. 5). Hart's fins are "rectangular in section except for
 * rounded leading edges" (p. 3), the rounded-fin case. Above M 1.5 fins raise the base suction
 * (Spahr &amp; Dickey, NACA TN 2360, cited by Hart p. 5 and Hoerner 1965 p. 16-11).</li>
 * <li>Skin friction of a non-perfect finish: fully turbulent, Niskanen (2009), "Development of an Open
 * Source model rocket simulation software", Sec. 3.4.1-3.4.2, Eqs. 3.78 and 3.82: a body joint or a
 * paint flaw above the critical protrusion height (0.05 mm at 60 m/s, Schlichting p. 348) trips the
 * layer, so "the boundary layer is assumed to be fully turbulent in all cases".</li>
 * <li>RASAero "Smooth (Zero Roughness)": RASAero II Users Manual p. 53, Table 1, equivalent sand
 * roughness 0.0 in.</li>
 * </ul>
 */
public class CorpusSizedConstantSourcesTest extends BaseTestCase {

	@AfterEach
	void reset() {
		AblationConfig.reset();
	}

	/** Hart configuration C (four fins at the base) with the given fin cross-section. */
	private static Rocket hartFinned(FinSet.CrossSection section) {
		Rocket rocket = BaseDragForebodyViscousTest.hartBody(true);
		for (RocketComponent c : rocket) {
			if (c instanceof FinSet fins) {
				fins.setCrossSection(section);
			}
		}
		return rocket;
	}

	@Test
	void hartFinsLowerOrKeepTheBaseDragUpToMach13() {
		AblationConfig.finnedBaseSubsonicAugmentation = false;
		Rocket a = BaseDragForebodyViscousTest.hartBody(false);
		Rocket square = hartFinned(FinSet.CrossSection.SQUARE);
		Rocket rounded = hartFinned(FinSet.CrossSection.ROUNDED);
		StringBuilder sb = new StringBuilder("Hart RM L52E06 Fig. 8: finned / finless body base drag\n");
		sb.append(String.format("%-6s %9s %9s %9s %12s %12s%n", "Mach", "C/A meas", "square", "rounded",
				"rounded old", "square old"));
		double[] machs = { 0.70, 0.80, 0.85, 0.90, 0.95, 1.00, 1.05, 1.10, 1.20, 1.30 };
		for (double m : machs) {
			double meas = Double.NaN;
			for (double[] row : BaseDragForebodyViscousTest.HART_FIG8) {
				if (row[0] == m) {
					meas = row[2] / row[1];
				}
			}
			AblationConfig.finnedBaseSubsonicAugmentation = false;
			double baseA = BaseDragForebodyViscousTest.bodyBaseCd(a, m);
			double rSquare = BaseDragForebodyViscousTest.bodyBaseCd(square, m) / baseA;
			double rRounded = BaseDragForebodyViscousTest.bodyBaseCd(rounded, m) / baseA;
			// The model with the corpus-sized constants on, for the printout.
			AblationConfig.finnedBaseSubsonicAugmentation = true;
			AblationConfig.finnedBaseRoundedFinScale = true;
			AblationConfig.finnedBaseRoundedFinRamp = true;
			AblationConfig.finnedBaseFourFinRamp = true;
			double oldRounded = BaseDragForebodyViscousTest.bodyBaseCd(rounded, m) / baseA;
			double oldSquare = BaseDragForebodyViscousTest.bodyBaseCd(square, m) / baseA;
			AblationConfig.reset();
			sb.append(String.format("%-6.2f %9.2f %9.3f %9.3f %12.3f %12.3f%n", m, meas, rSquare, rRounded, oldRounded,
					oldSquare));
			// Hart: C/A between 0.77 and 0.90 over M 0.7-1.1, fins never raise the base drag. The base
			// law itself (upstream 0.12 + 0.13 M^2 and the transonic polynomial) is not this test's subject,
			// so the check is the sign of the fin effect: no augmentation.
			assertEquals(1.0, rSquare, 1e-9, "square fins at M " + m);
			assertEquals(1.0, rRounded, 1e-9, "rounded fins at M " + m);
			if (!Double.isNaN(meas)) {
				assertTrue(meas < 1.0, "Hart measured a lower finned base drag at M " + m);
			}
		}
		TestLog.println(sb);
	}

	@Test
	void finnedBaseAugmentationUnchangedFromMach15() {
		// Spahr & Dickey (NACA TN 2360) at M 1.5 and 2.0, and the Basic Finner anchor at M 2 (ADA636861):
		// the supersonic augmentation is not touched by the subsonic switch.
		Rocket square = hartFinned(FinSet.CrossSection.SQUARE);
		for (double m : new double[] { 1.5, 2.0, 2.5, 3.5 }) {
			AblationConfig.finnedBaseSubsonicAugmentation = true;
			double on = BaseDragForebodyViscousTest.bodyBaseCd(square, m);
			AblationConfig.finnedBaseSubsonicAugmentation = false;
			double off = BaseDragForebodyViscousTest.bodyBaseCd(square, m);
			assertEquals(on, off, 1e-12, "M " + m);
		}
	}

	/**
	 * Niskanen (2009) Eqs. 3.78 and 3.82 with the Hoerner (1965) Eq. 6-21 body form factor, for a
	 * zero-roughness cone-cylinder at M 0.3 at sea level: Cf = (1 - 0.1 M^2) / (1.50 ln Re - 5.6)^2 on
	 * the wetted area, Re on the rocket length.
	 */
	@Test
	void nonPerfectFinishFrictionIsFullyTurbulent() {
		AblationConfig.laminarRunHaircut = false;
		double r = 0.05, noseLength = 0.30, tubeLength = 1.20;
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.CONICAL, noseLength, r);
		nose.setFinish(ExternalComponent.Finish.MIRROR);
		stage.addChild(nose);
		BodyTube tube = new BodyTube(tubeLength, r, 0.002);
		tube.setFinish(ExternalComponent.Finish.MIRROR);
		stage.addChild(tube);
		rocket.enableEvents();
		FlightConfiguration config = rocket.getSelectedConfiguration();

		double mach = 0.3;
		FlightConditions fc = new FlightConditions(config);
		fc.setMach(mach);
		fc.setAOA(0);
		double friction = new BarrowmanCalculator().getAerodynamicForces(config, fc, new WarningSet()).getFrictionCD();

		double length = noseLength + tubeLength;
		double re = fc.getVelocity() * config.getLengthAerodynamic() / fc.getAtmosphericConditions().getKinematicViscosity();
		double cf = (1 - 0.1 * mach * mach) / Math.pow(1.50 * Math.log(re) - 5.6, 2);
		double wet = Math.PI * r * Math.hypot(r, noseLength) + 2 * Math.PI * r * tubeLength;
		double ld = (length + 0.0001) / (2 * r);
		double formFactor = 1 + 1.5 / Math.pow(ld, 1.5) + 7 / Math.pow(ld, 3);
		double expected = cf * wet / (Math.PI * r * r) * formFactor;
		TestLog.printf("fully turbulent friction CD: model %.5f, Niskanen Eq. 3.78/3.82 %.5f (Re %.3g)%n", friction,
				expected, re);
		assertEquals(expected, friction, 0.005 * expected);

		// The former laminar-run haircut lowered it by up to 3%.
		AblationConfig.laminarRunHaircut = true;
		double haircut = new BarrowmanCalculator().getAerodynamicForces(config, fc, new WarningSet()).getFrictionCD();
		assertTrue(haircut < friction && haircut >= 0.97 * friction);
	}

	@Test
	void rasaeroSmoothFinishIsZeroRoughness() {
		ExternalComponent.Finish finish = RASAeroCommonConstants.RASAERO_TO_OPENROCKET_SURFACE(
				RASAeroCommonConstants.FINISH_SMOOTH, new WarningSet());
		assertEquals("Smooth (Zero Roughness)", RASAeroCommonConstants.FINISH_SMOOTH);
		assertEquals(0.0, finish.getRoughnessSize(), 0.0, "RASAero II Users Manual p. 53, Table 1: 0.0 in");
	}
}
