package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AblationConfig;
import info.openrocket.core.aerodynamics.BarrowmanDragCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.util.BaseTestCase;

/**
 * Supersonic pressure drag of round-nosed fin sections (FinSetCalc.airfoilLeadingEdgeCD and the
 * ROUNDED plate section) against measured section drag.
 * <ul>
 * <li>NACA RM L9L16 (Rainey, 1950), Fig. 12: two-dimensional pressure drag (from orifice pressures,
 * no friction) of an NACA 65-009 section at zero lift, Langley 9-inch tunnel, R about 1e6:
 * c_dp = 0.0476, 0.0430, 0.0416 at M 1.62, 1.93, 2.40 (digitized; the report gives the ratios to the
 * 9 % circular arc's linear theory as 1.4, 1.6 and 2.1, p. 9; probable error +-0.0008, p. 6).</li>
 * <li>Holder and Chinneck (Aeronautical Quarterly 1954), in Hoerner, Fluid-Dynamic Drag, p. 16-17
 * Fig. 22: pressure drag of the semicircular edge (x/t = 0.5) of a plate, on its frontal area,
 * C_D = 0.95 at M 1.4 and 1.085 at M 1.8 (digitized). The figure's two labels sit between the
 * curves; the upper curve is M 1.8, since its flat-face value (x/t = 0) is 1.47 and the lower's 1.36,
 * which are Hoerner's own Eq. 16-21 with K = 0.93 for a flat face (p. 16-15): 1.47 at M 1.8 and 1.34
 * at M 1.4.</li>
 * </ul>
 */
public class AirfoilRoundNoseDragTest extends BaseTestCase {

	private static final double IN = 0.0254;
	private static final double CHORD = 3.0 * IN; // RM L9L16 Fig. 1
	private static final double SPAN = 30.0 * IN; // nearly two-dimensional: the pair has A = 20

	/** The AIRFOIL nose law is behind {@link AblationConfig#airfoilNoseRadius} (default off; see its javadoc). */
	@BeforeEach
	void enableAirfoilNose() {
		AblationConfig.airfoilNoseRadius = true;
	}

	@AfterEach
	void resetSwitches() {
		AblationConfig.reset();
	}

	/** One unswept rectangular fin of the given thickness ratio on a 4 in body. */
	private static TrapezoidFinSet fin(FinSet.CrossSection section, double thicknessRatio) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 16 * IN, 2 * IN));
		BodyTube body = new BodyTube(64 * IN, 2 * IN);
		stage.addChild(body);
		TrapezoidFinSet f = new TrapezoidFinSet(1, CHORD, CHORD, 0, SPAN);
		f.setThickness(thicknessRatio * CHORD);
		f.setCrossSection(section);
		body.addChild(f);
		return f;
	}

	/** Fin pressure drag on the fin's planform area (the section c_dp for this nearly 2-D wing). */
	private static double sectionCD(FinSet f, double mach) {
		FlightConditions c = new FlightConditions(f.getRocket().getSelectedConfiguration());
		c.setMach(mach);
		double cd = new FinSetCalc(f).calculatePressureCD(c, BarrowmanDragCalculator.calculateStagnationCD(mach),
				BarrowmanDragCalculator.calculateBaseCD(mach), new WarningSet());
		return cd * c.getRefArea() / (CHORD * SPAN);
	}

	private static final double[] MACH = { 1.62, 1.93, 2.40 };
	private static final double[] RAINEY_CDP = { 0.0476, 0.0430, 0.0416 };

	@Test
	void naca65009SectionDragAtSupersonicSpeeds() {
		TrapezoidFinSet airfoil = fin(FinSet.CrossSection.AIRFOIL, 0.09);
		// The same section with the 65-009's own leading-edge radius, 0.51 % c (Abbott and von Doenhoff,
		// Appendix I, as recomputed by PDAS naca456): a stated radius is a biconvex plus that nose.
		TrapezoidFinSet stated = fin(FinSet.CrossSection.AIRFOIL, 0.09);
		stated.setLeadingEdgeRadius(0.0051 * CHORD);
		double sumAbs = 0;
		for (int i = 0; i < MACH.length; i++) {
			double model = sectionCD(airfoil, MACH[i]);
			double own = sectionCD(stated, MACH[i]);
			AblationConfig.airfoilNoseRadius = false;
			double upstream = sectionCD(airfoil, MACH[i]);
			AblationConfig.airfoilNoseRadius = true;
			double err = model / RAINEY_CDP[i] - 1;
			sumAbs += Math.abs(err);
			System.out.printf("M %.2f  RM L9L16 %.4f  four-digit nose %.4f (%+.1f%%)  65-009 nose %.4f (%+.1f%%)  upstream %.4f (%+.0f%%)%n",
					MACH[i], RAINEY_CDP[i], model, 100 * err, own, 100 * (own / RAINEY_CDP[i] - 1),
					upstream, 100 * (upstream / RAINEY_CDP[i] - 1));
			assertTrue(Math.abs(err) < 0.12, "M " + MACH[i] + ": " + model + " vs " + RAINEY_CDP[i]);
			// the stated 65-009 radius brackets the data from below (the near-nose compression beyond
			// linear theory is not modelled), the four-digit radius is larger than the 65-009's
			assertTrue(own < RAINEY_CDP[i] && own > 0.7 * RAINEY_CDP[i], "65-009 radius at M " + MACH[i]);
			// upstream's whole-thickness cylinder was 2.5-3 times the measured drag
			assertTrue(upstream > 2.5 * RAINEY_CDP[i], "premise: upstream at M " + MACH[i]);
		}
		assertTrue(sumAbs / MACH.length < 0.08, "mean |error| " + sumAbs / MACH.length);
	}

	/**
	 * The nose term is the Newtonian half cylinder (2/3) Cp_max (2r) of the four-digit radius
	 * r = 1.1019 (t/c)^2 c: the AIRFOIL drag exceeds the sharp biconvex of the same t/c by exactly that.
	 */
	@Test
	void airfoilNoseIsTheFourDigitRadius() {
		double mach = 2.0, tau = 0.06;
		TrapezoidFinSet naca = fin(FinSet.CrossSection.AIRFOIL, tau);
		TrapezoidFinSet biconvex = fin(FinSet.CrossSection.AIRFOIL, tau);
		biconvex.setLeadingEdgeRadius(0);
		double cpMax = BarrowmanDragCalculator.calculateStagnationCD(mach) / 0.85;
		double nose = 2.0 / 3.0 * cpMax * 2 * FinSetCalc.NACA_FOUR_DIGIT_NOSE_RADIUS * tau * tau;
		assertEquals(nose, sectionCD(naca, mach) - sectionCD(biconvex, mach), 1e-9);
	}

	/** At and below M 0.8 the AIRFOIL leading edge is upstream's; above, the drag is continuous. */
	@Test
	void subsonicUnchangedAndContinuous() {
		TrapezoidFinSet airfoil = fin(FinSet.CrossSection.AIRFOIL, 0.09);
		for (double mach : new double[] { 0.3, 0.6, 0.8 }) {
			double on = sectionCD(airfoil, mach);
			AblationConfig.airfoilNoseRadius = false;
			double off = sectionCD(airfoil, mach);
			AblationConfig.airfoilNoseRadius = true;
			assertEquals(off, on, 0.0, "M " + mach);
		}
		double previous = sectionCD(airfoil, 0.8);
		double largestStep = 0;
		for (double mach = 0.801; mach <= 3.0; mach += 0.001) {
			double cd = sectionCD(airfoil, mach);
			largestStep = Math.max(largestStep, Math.abs(cd - previous));
			previous = cd;
		}
		assertTrue(largestStep < 0.002, "largest step per 0.001 Mach " + largestStep);
	}

	/**
	 * A ROUNDED fin is a plate with half-round edges: its leading edge keeps upstream's cylinder, which
	 * Holder and Chinneck's semicircular edge confirms within 4 %, and it has no thickness wave drag,
	 * since its flat faces carry no axial force.
	 */
	@Test
	void roundedEdgeIsAHalfCylinder() {
		double tau = 0.04;
		TrapezoidFinSet rounded = fin(FinSet.CrossSection.ROUNDED, tau);
		double[] mach = { 1.4, 1.8 };
		double[] holderChinneck = { 0.95, 1.085 };
		for (int i = 0; i < mach.length; i++) {
			double frontal = sectionCD(rounded, mach[i]) / tau;
			System.out.printf("ROUNDED edge M %.1f: %.3f (Holder-Chinneck %.2f)%n", mach[i], frontal, holderChinneck[i]);
			assertEquals(holderChinneck[i], frontal, 0.06 * holderChinneck[i], "M " + mach[i]);
			AblationConfig.roundedFinPlateSection = false;
			assertTrue(sectionCD(rounded, mach[i]) / tau > frontal, "the biconvex term was additional");
			AblationConfig.roundedFinPlateSection = true;
		}
	}
}
