package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Map;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.BarrowmanDragCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.aerodynamics.shocks.ObliqueShockSolver;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestRockets;

/**
 * Fin-model regressions from the pre-release review: hexagonal leading-edge drag across
 * shock detachment (F10), fin CNa behind a flare (local q), the transonic-similarity
 * thickness fade and the transonic Hermite slope at nonzero alpha.
 */
public class FinReviewFixesTest extends BaseTestCase {

	private static final double LE_SWEEP_DEG = 48.2;

	/** MESOS-booster-like HEXAGONAL fin: 4.7 mm stock, 19.1 mm bevel (7.0 deg), 48.2 deg LE sweep. */
	private static TrapezoidFinSet hexFins() {
		Rocket rocket = TestRockets.makeEstesAlphaIII();
		TrapezoidFinSet fins = (TrapezoidFinSet) rocket.getChild(0).getChild(1).getChild(0);
		fins.setCrossSection(FinSet.CrossSection.HEXAGONAL);
		fins.setFinCount(4);
		fins.setRootChord(0.25);
		fins.setTipChord(0.08);
		fins.setHeight(0.12);
		fins.setSweep(0.12 * Math.tan(Math.toRadians(LE_SWEEP_DEG)));
		fins.setThickness(0.0047);
		fins.setLeadingEdgeBevelLength(0.0191);
		return fins;
	}

	private static double pressureCD(TrapezoidFinSet fins, double mach) {
		FlightConditions c = new FlightConditions(((Rocket) fins.getRoot()).getSelectedConfiguration());
		c.setMach(mach);
		return new FinSetCalc(fins).calculatePressureCD(c, BarrowmanDragCalculator.calculateStagnationCD(mach),
				BarrowmanDragCalculator.calculateBaseCD(mach), new WarningSet());
	}

	@Test
	public void hexagonalPressureDragHasNoDipAcrossShockDetachment() {
		// Premise: at M 2 the leading-edge-normal wedge exceeds the attachment limit.
		double cosLE = Math.cos(Math.toRadians(LE_SWEEP_DEG));
		double thetaNormal = Math.atan(Math.tan(Math.atan(0.00235 / 0.0191)) / cosLE);
		assertTrue(thetaNormal > ObliqueShockSolver.maxDeflectionAngle(2.0 * cosLE), "shock detached at M2");

		TrapezoidFinSet fins = hexFins();
		// The detachment logic alone, on the simple-sweep wave drag (monotonic in Mach here)
		info.openrocket.core.aerodynamics.AblationConfig.finWaveDragAreaRule = false;
		try {
			double prev = pressureCD(fins, 1.5);
			for (double m = 1.51; m <= 2.6; m += 0.01) {
				double cd = pressureCD(fins, m);
				// Before the fix the drag fell to about a third at M2 (detached) and doubled again
				// when the shock re-attached near M2.2.
				assertTrue(cd <= prev * (1 + 1e-9), "fin pressure CD rises again at M" + m);
				prev = cd;
			}
		} finally {
			info.openrocket.core.aerodynamics.AblationConfig.reset();
		}
		// With the area-rule wave drag the drag has a genuine (averaged) peak where the leading edge
		// turns supersonic (M 1.5 here), so it is not monotonic; it must still have no dip: no step of
		// more than 2 % per 0.01 in Mach either way.
		double prev = pressureCD(fins, 1.5);
		for (double m = 1.51; m <= 2.6; m += 0.01) {
			double cd = pressureCD(fins, m);
			assertTrue(Math.abs(cd / prev - 1) < 0.02, "fin pressure CD step at M" + m + ": " + cd / prev);
			prev = cd;
		}
	}

	/** Nose, body of radius r1, optional flare to r2 and a long booster with fins at the aft end. */
	private static Rocket finnedBody(double r1, double r2) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.30, r1));
		stage.addChild(new BodyTube(0.60, r1, 0.002));
		if (r2 > r1) {
			Transition flare = new Transition();
			flare.setShapeType(Transition.Shape.CONICAL);
			flare.setForeRadius(r1);
			flare.setAftRadius(r2);
			flare.setLength(0.06);
			stage.addChild(flare);
		}
		BodyTube booster = new BodyTube(1.50, r2, 0.002);
		stage.addChild(booster);
		TrapezoidFinSet fins = new TrapezoidFinSet(4, 0.20, 0.08, 0.10, 0.10);
		fins.setThickness(0.004);
		fins.setAxialMethod(AxialMethod.BOTTOM);
		fins.setAxialOffset(0.0);
		booster.addChild(fins);
		rocket.enableEvents();
		rocket.getSelectedConfiguration().setAllStages();
		return rocket;
	}

	private static double finCNa(Rocket rocket, double mach) {
		FlightConditions c = new FlightConditions(rocket.getSelectedConfiguration());
		c.setMach(mach);
		c.setAOA(Math.toRadians(1));
		Map<RocketComponent, AerodynamicForces> forces = new BarrowmanCalculator()
				.getForceAnalysis(rocket.getSelectedConfiguration(), c, new WarningSet());
		for (Map.Entry<RocketComponent, AerodynamicForces> e : forces.entrySet()) {
			if (e.getKey() instanceof FinSet) {
				return e.getValue().getCP().getWeight();
			}
		}
		throw new AssertionError("no fin forces");
	}

	@Test
	public void finsFarBehindAFlareKeepTheirLift() {
		double mach = 3.0;
		double stepped = finCNa(finnedBody(0.04, 0.06), mach);
		double straight = finCNa(finnedBody(0.06, 0.06), mach);
		// Before the fix the body-surface q ratio (~0.79 here) cut the whole fin's lift.
		assertTrue(stepped >= 0.98 * straight,
				"fin CNa behind a flare " + stepped + " vs straight body " + straight);
	}

	private static TrapezoidFinSet thinFins(double thickness) {
		Rocket rocket = TestRockets.makeEstesAlphaIII();
		TrapezoidFinSet fins = (TrapezoidFinSet) rocket.getChild(0).getChild(1).getChild(0);
		fins.setCrossSection(FinSet.CrossSection.SQUARE);
		fins.setRootChord(0.10);
		fins.setTipChord(0.10);
		fins.setSweep(0.0);
		fins.setHeight(0.08);
		fins.setThickness(thickness);
		return fins;
	}

	private static double cna1(TrapezoidFinSet fins, double mach, double alpha) {
		FlightConditions c = new FlightConditions(((Rocket) fins.getRoot()).getSelectedConfiguration());
		c.setMach(mach);
		c.setAOA(alpha);
		return new FinSetCalc(fins).calculateFinCNa1(c, mach);
	}

	@Test
	public void transonicSimilarityHasNoStepInThickness() {
		// t/c straddling the former hard 0.01 cutoff (chord 0.1 m)
		for (double mach : new double[] { 1.05, 1.10 }) {
			double below = cna1(thinFins(0.000999), mach, 0.01);
			double above = cna1(thinFins(0.001001), mach, 0.01);
			// Before the fix the 0.2 % thickness change stepped CNa by 6.7 %.
			assertEquals(below, above, 2e-3 * below, "CNa across t/c 0.01 at M" + mach);
		}
	}

	@Test
	public void transonicHermiteMatchesTheSupersonicSlopeAtAlpha() {
		TrapezoidFinSet fins = thinFins(0.002);
		double alpha = Math.toRadians(10);
		double h = 1e-4;
		double left = (cna1(fins, 1.5, alpha) - cna1(fins, 1.5 - h, alpha)) / h;
		double right = (cna1(fins, 1.5 + h, alpha) - cna1(fins, 1.5, alpha)) / h;
		// Before the fix the slope from the left omitted d(K2 alpha + K3 alpha^2)/dM: -1.34 at 10 deg.
		assertEquals(right, left, 0.02 * Math.abs(right), "dCNa/dM at M1.5, alpha 10 deg");
	}
}
