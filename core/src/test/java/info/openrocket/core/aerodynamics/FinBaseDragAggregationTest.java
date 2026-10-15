package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Map;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.barrowman.FinSetCalc;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.util.BaseTestCase;

/**
 * Cross-class contract: FinSetCalc returns the square-fin trailing-edge base drag of one fin (F3), and
 * BarrowmanDragCalculator multiplies it by the fin set's instance count, so the rocket total carries
 * exactly N times the per-fin value (the two-dimensional base coefficient times span * t / Sref per fin;
 * upstream OpenRocket used the axisymmetric baseCD).
 */
public class FinBaseDragAggregationTest extends BaseTestCase {

	private static final double BODY_RADIUS = 0.025;
	private static final double SPAN = 0.08;
	private static final double THICKNESS = 0.004;

	@Test
	public void squareFinBaseDragTotalIsFinCountTimesPerFinValue() {
		for (int count : new int[] { 3, 6 }) {
			for (double mach : new double[] { 0.5, 2.0 }) {
				Rocket rocket = new Rocket();
				AxialStage stage = new AxialStage();
				rocket.addChild(stage);
				stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.2, BODY_RADIUS));
				BodyTube body = new BodyTube(0.6, BODY_RADIUS, 0.002);
				stage.addChild(body);
				TrapezoidFinSet fins = new TrapezoidFinSet(count, 0.1, 0.05, 0.03, SPAN);
				fins.setCrossSection(FinSet.CrossSection.SQUARE);
				fins.setThickness(THICKNESS);
				fins.setAxialMethod(AxialMethod.BOTTOM);
				fins.setAxialOffset(0.0);
				body.addChild(fins);
				rocket.enableEvents();

				FlightConfiguration config = rocket.getSelectedConfiguration();
				FlightConditions conditions = new FlightConditions(config);
				conditions.setMach(mach);
				conditions.setAOA(0.0);

				BarrowmanCalculator calc = new BarrowmanCalculator();
				Map<RocketComponent, AerodynamicForces> map = calc.getForceAnalysis(config, conditions, new WarningSet());

				// The trailing edge is a two-dimensional base whose coefficient depends on the fin's own
				// friction (TwoDimensionalBaseDrag), which the calculator passes per instance.
				double perFin = new FinSetCalc(fins).calculateComponentBaseCD(conditions,
						BarrowmanDragCalculator.calculateBaseCD(mach), map.get(fins).getFrictionCD(), new WarningSet());
				double coefficient = perFin * conditions.getRefArea() / (SPAN * THICKNESS);
				assertTrue(coefficient > BarrowmanDragCalculator.calculateBaseCD(mach),
						"planar base above the axisymmetric one at M " + mach + ": " + coefficient);
				assertEquals(perFin, map.get(fins).getBaseCD(), 1e-12, count + " fins, M " + mach + ": per-fin value");

				double symmetricBase = 0;
				for (RocketComponent c : config.getActiveComponents()) {
					if (c instanceof NoseCone || c instanceof BodyTube) {
						symmetricBase += map.get(c).getBaseCD();
					}
				}
				double total = calc.getAerodynamicForces(config, conditions, new WarningSet()).getBaseCD();
				assertEquals(symmetricBase + count * perFin, total, 1e-12, count + " fins, M " + mach + ": total");
			}
		}
	}
}
