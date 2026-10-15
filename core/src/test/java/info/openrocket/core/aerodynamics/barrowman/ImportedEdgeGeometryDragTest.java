package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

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
 * The edge geometry the RASAero importer supplies (FX3, LE radius, sharp biconvex, nose tip
 * radius) against the closed-form theory each term implements. RASAero II's outputs on comparison
 * cases (A1, D6, D7, D14-D16, B13-B14) agree with the same laws within a few percent.
 */
public class ImportedEdgeGeometryDragTest extends BaseTestCase {

	static final double IN = 0.0254;

	/** 4 in body, 4 unswept rectangular fins, 6 in chord, 4 in span, 1/8 in thick. */
	static TrapezoidFinSet fins(FinSet.CrossSection section) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 16 * IN, 2 * IN);
		stage.addChild(nose);
		BodyTube body = new BodyTube(64 * IN, 2 * IN);
		stage.addChild(body);
		TrapezoidFinSet f = new TrapezoidFinSet(4, 6 * IN, 6 * IN, 0, 4 * IN);
		f.setThickness(0.125 * IN);
		f.setCrossSection(section);
		body.addChild(f);
		return f;
	}

	static double pressureCD(FinSet f, double mach) {
		FlightConditions c = new FlightConditions(f.getRocket().getSelectedConfiguration());
		c.setMach(mach);
		return new FinSetCalc(f).calculatePressureCD(c, BarrowmanDragCalculator.calculateStagnationCD(mach),
				BarrowmanDragCalculator.calculateBaseCD(mach), new WarningSet());
	}

	static double refArea(FinSet f) {
		return new FlightConditions(f.getRocket().getSelectedConfiguration()).getRefArea();
	}

	/** Ackeret, per fin: D / q = t^2 s (1/x1 + 1/x3) / beta for an unswept hexagonal fin. */
	@Test
	void trailingBevelEntersAsAckeretWedge() {
		double mach = 2.5, beta = Math.sqrt(mach * mach - 1), t = 0.125 * IN, s = 4 * IN;
		TrapezoidFinSet sym = fins(FinSet.CrossSection.HEXAGONAL);
		sym.setLeadingEdgeBevelLength(1.0 * IN);
		TrapezoidFinSet asym = fins(FinSet.CrossSection.HEXAGONAL);
		asym.setLeadingEdgeBevelLength(1.0 * IN);
		asym.setTrailingEdgeBevelLength(2.0 * IN);
		double delta = (pressureCD(asym, mach) - pressureCD(sym, mach)) * refArea(sym);
		// (bevels long enough that neither wedge term reaches its stagnation / base bound)
		double expected = t * t * s * (1 / (2.0 * IN) - 1 / (1.0 * IN)) / beta;
		assertEquals(expected, delta, 0.02 * Math.abs(expected));
	}

	/** A stated LE radius adds the modified-Newtonian half cylinder (2/3) Cp_max (2 r) s. */
	@Test
	void leadingEdgeRadiusIsNewtonianHalfCylinder() {
		double mach = 3.0, r = 0.02 * IN, s = 4 * IN;
		TrapezoidFinSet sharp = fins(FinSet.CrossSection.HEXAGONAL);
		sharp.setLeadingEdgeBevelLength(1.0 * IN);
		TrapezoidFinSet round = fins(FinSet.CrossSection.HEXAGONAL);
		round.setLeadingEdgeBevelLength(1.0 * IN);
		round.setLeadingEdgeRadius(r);
		double delta = (pressureCD(round, mach) - pressureCD(sharp, mach)) * refArea(sharp);
		double cpMax = BarrowmanDragCalculator.calculateStagnationCD(mach) / 0.85;
		assertEquals(2.0 / 3.0 * cpMax * 2 * r * s, delta, 1e-12);
		// subsonic leading edge: untouched
		assertEquals(pressureCD(sharp, 0.6), pressureCD(round, 0.6), 0);
	}

	/** A stated (zero) LE radius makes an AIRFOIL a sharp biconvex: no round-nose term. */
	@Test
	void sharpBiconvexHasNoRoundNoseDrag() {
		TrapezoidFinSet naca = fins(FinSet.CrossSection.AIRFOIL);
		TrapezoidFinSet biconvex = fins(FinSet.CrossSection.AIRFOIL);
		biconvex.setLeadingEdgeRadius(0);
		double mach = 2.0;
		double s = 4 * IN, t = 0.125 * IN, c = 6 * IN, beta = Math.sqrt(3);
		// biconvex wave drag only: (16/3) (t/c)^2 / beta on the planform. The fin pair is a rectangular
		// wing with A beta = 2.3 > 1, which has the two-dimensional drag (ARC C.P. 313, Section 3.13);
		// the area-rule quadrature reproduces it within 0.5 %.
		double expected = 16.0 / 3.0 * (t / c) * (t / c) / beta * s * c / refArea(naca);
		assertEquals(expected, pressureCD(biconvex, mach), 5e-3 * expected);
		// round-nosed airfoil keeps its leading-edge term
		assertEquals(true, pressureCD(naca, mach) > 2 * expected);
	}

	/** Blunted nose: C_D,sharp (1 - b^2) + (Cp_max / 2) b^2 on the nose base area. */
	@Test
	void bluntNoseIsAreaWeightedNewtonianCap() {
		double mach = 3.0;
		TrapezoidFinSet f = fins(FinSet.CrossSection.HEXAGONAL);
		NoseCone nose = (NoseCone) f.getRocket().getChild(0).getChild(0);
		FlightConditions c = new FlightConditions(f.getRocket().getSelectedConfiguration());
		c.setMach(mach);
		double sharp = new SymmetricComponentCalc(nose).calculatePressureCD(c, 0, 0, new WarningSet());
		nose.setBluntTipRadius(0.6 * IN);
		double blunt = new SymmetricComponentCalc(nose).calculatePressureCD(c, 0, 0, new WarningSet());
		double b2 = 0.3 * 0.3;
		double cap = BarrowmanDragCalculator.calculateStagnationCD(mach) / 0.85 / 2;
		double baseOverRef = Math.PI * nose.getAftRadius() * nose.getAftRadius() / c.getRefArea();
		assertEquals(sharp * (1 - b2) + cap * b2 * baseOverRef, blunt, 1e-9 * blunt);
	}
}
