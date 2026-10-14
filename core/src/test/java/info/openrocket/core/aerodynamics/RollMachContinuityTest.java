package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.barrowman.FinSetCalc;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.Transformation;

/**
 * Roll forcing (fin cant) and roll damping of a fin set swept through Mach 0.3-4: neither may
 * jump between neighbouring Mach numbers, in particular across the transonic interpolation
 * (M 0.9-1.5) and the supersonic Mach-cone span limit, and the damping must vanish without spin.
 */
public class RollMachContinuityTest extends BaseTestCase {

	private static final double CANT = Math.toRadians(1.0);
	private static final double ROLL_RATE = 5.0;
	private static final double MACH_STEP = 1e-3;

	private TrapezoidFinSet fins;

	private FinSetCalc buildFinCalc() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.30, 0.05));
		BodyTube body = new BodyTube(1.0, 0.05, 0.002);
		stage.addChild(body);

		fins = new TrapezoidFinSet();
		fins.setFinCount(4);
		fins.setRootChord(0.15);
		fins.setTipChord(0.06);
		fins.setSweep(0.08);
		fins.setHeight(0.10);
		fins.setThickness(0.004);
		fins.setCrossSection(FinSet.CrossSection.SQUARE);
		fins.setCantAngle(CANT);
		body.addChild(fins);
		return new FinSetCalc(fins);
	}

	private AerodynamicForces forces(FinSetCalc calc, double mach, double rollRate) {
		FlightConditions conditions = new FlightConditions(fins.getRocket().getSelectedConfiguration());
		conditions.setMach(mach);
		conditions.setAOA(Math.toRadians(1.0));
		conditions.setRollRate(rollRate);
		AerodynamicForces f = new AerodynamicForces().zero();
		calc.calculateNonaxialForces(conditions, Transformation.IDENTITY, f, new WarningSet());
		return f;
	}

	@Test
	public void rollForcingAndDampingAreContinuousInMach() {
		FinSetCalc calc = buildFinCalc();
		int n = (int) Math.round((4.0 - 0.3) / MACH_STEP) + 1;
		double[] forcing = new double[n];
		double[] damping = new double[n];
		for (int i = 0; i < n; i++) {
			double mach = 0.3 + i * MACH_STEP;
			AerodynamicForces f = forces(calc, mach, ROLL_RATE);
			assertTrue(Double.isFinite(f.getCrollForce()) && Double.isFinite(f.getCrollDamp()),
					"roll coefficients must be finite at M " + mach);
			forcing[i] = f.getCrollForce();
			damping[i] = f.getCrollDamp();
		}
		assertNoStep(forcing, "roll forcing");
		assertNoStep(damping, "roll damping");
	}

	/**
	 * A step between two neighbouring Mach numbers shows up as one difference much larger than
	 * the differences on either side of it; a change of slope (the ends of the transonic
	 * interpolation) does not.
	 */
	private static void assertNoStep(double[] values, String name) {
		for (int i = 1; i < values.length - 2; i++) {
			double step = Math.abs(values[i + 1] - values[i]);
			double neighbours = Math.max(Math.abs(values[i] - values[i - 1]), Math.abs(values[i + 2] - values[i + 1]));
			assertTrue(step <= 3 * neighbours + 1e-9 * Math.abs(values[i]),
					name + " steps by " + step + " at M " + (0.3 + i * MACH_STEP) + " against " + neighbours);
		}
	}

	@Test
	public void rollDampingVanishesWithoutSpin() {
		FinSetCalc calc = buildFinCalc();
		for (double mach : new double[] { 0.5, 1.2, 2.5 }) {
			AerodynamicForces f = forces(calc, mach, 0.0);
			assertEquals(0.0, f.getCrollDamp(), 0.0, "roll damping without spin at M " + mach);
			assertTrue(f.getCrollForce() > 0, "canted fins force roll at M " + mach);
		}
	}
}
