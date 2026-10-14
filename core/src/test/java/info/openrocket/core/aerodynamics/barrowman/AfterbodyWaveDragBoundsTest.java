package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.SplittableRandom;

import org.junit.jupiter.api.Test;

import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestLog;

/**
 * Property test of {@link AfterbodyWaveDrag} over random transition geometries: every shape at
 * shape parameters down to 0.1 (whose ends are near-vertical), fineness length / (d_fore - d_aft)
 * 0.3-12, behind random noses, tubes and short steep shoulders or flares. Fuzz round 5 found
 * afterbody pressure drag coefficients of 10-60 on the annulus area, of either sign, and steps of
 * 3-9 % of the rocket's drag per 0.002 of Mach, from linear theory applied to near-vertical
 * profile ends and to steep kinks ahead of the afterbody.
 */
public class AfterbodyWaveDragBoundsTest extends BaseTestCase {

	private static final Transition.Shape[] SHAPES = { Transition.Shape.CONICAL, Transition.Shape.OGIVE,
			Transition.Shape.ELLIPSOID, Transition.Shape.POWER, Transition.Shape.PARABOLIC, Transition.Shape.HAACK };
	private static final double GAMMA = 1.4;
	private static final double STEP = 0.002;

	private static double u(SplittableRandom r, double lo, double hi) {
		return lo + (hi - lo) * r.nextDouble();
	}

	private static Transition transition(SplittableRandom r, double r1, double r2, double length) {
		Transition t = new Transition();
		Transition.Shape shape = SHAPES[r.nextInt(SHAPES.length)];
		t.setShapeType(shape);
		if (shape.usesParameter()) {
			t.setShapeParameter(shape == Transition.Shape.HAACK ? u(r, 0, 1.0 / 3) : u(r, 0.1, 1.0));
		}
		t.setForeRadiusAutomatic(false);
		t.setAftRadiusAutomatic(false);
		t.setForeRadius(r1);
		t.setAftRadius(r2);
		t.setLength(length);
		return t;
	}

	/** A random body ending in a contracting transition, which is returned. */
	static Transition randomAfterbody(long seed) {
		SplittableRandom r = new SplittableRandom(seed);
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		double radius = u(r, 0.005, 0.2);
		NoseCone nose = new NoseCone(SHAPES[r.nextInt(SHAPES.length)], u(r, 0.5, 8) * 2 * radius, radius);
		if (nose.getShapeType().usesParameter()) {
			nose.setShapeParameter(nose.getShapeType() == Transition.Shape.HAACK ? u(r, 0, 1.0 / 3) : u(r, 0.1, 1.0));
		}
		stage.addChild(nose);
		int parts = r.nextInt(4);
		for (int i = 0; i < parts; i++) {
			if (r.nextBoolean()) {
				stage.addChild(new BodyTube(u(r, 0.0, 8) * 2 * radius + 1e-3, radius, 0.001));
			} else {
				double r2 = radius * u(r, 0.6, 1.6);
				stage.addChild(transition(r, radius, r2, u(r, 0.02, 3) * 2 * Math.abs(r2 - radius) + 1e-3));
				radius = r2;
			}
		}
		if (r.nextBoolean()) {
			stage.addChild(new BodyTube(u(r, 0.0, 4) * 2 * radius + 1e-3, radius, 0.001));
		}
		double ra = radius * (r.nextInt(8) == 0 ? 0 : u(r, 0.0, 0.98));
		Transition aft = transition(r, radius, ra, u(r, 0.3, 12) * 2 * (radius - ra));
		stage.addChild(aft);
		return aft;
	}

	/**
	 * Over M 0.8-10 the afterbody wave drag stays finite, below the vacuum limit on the annulus,
	 * 2 / (gamma M^2) (the pressure on the afterbody cannot fall below zero; DATCOM Fig.
	 * 4.2.3.1-65), and above minus the stagnation pressure coefficient on it; below M 1.2 the
	 * limits at M 1.2 apply, since the transonic development only scales the M 1.2 value down. Per
	 * 0.002 of Mach it changes by at most 0.021 of the largest admissible M 1.2 drag, which is the
	 * steepest slope of DATCOM Fig. 4.2.3.1-26's development (about 10 per unit Mach, just above
	 * M 1) applied to it.
	 */
	@Test
	void afterbodyWaveDragIsBoundedAndContinuousInMach() {
		int n = 300;
		double worstRatio = 0;
		double worstStep = 0;
		double worstNegative = 0;
		for (int i = 0; i < n; i++) {
			long seed = 16_000_000L + i;
			Transition aft = randomAfterbody(seed);
			AfterbodyWaveDrag w = new AfterbodyWaveDrag(aft);
			double rf = aft.getForeRadius();
			double ra = aft.getAftRadius();
			double annulus = Math.PI * (rf * rf - ra * ra);
			double scale = AfterbodyWaveDrag.stagnationCp(AfterbodyWaveDrag.LINEAR_THEORY_MACH) * annulus;
			double prev = Double.NaN;
			for (int k = 0; k <= Math.round((10 - 0.8) / STEP); k++) {
				double mach = 0.8 + k * STEP;
				double m = Math.max(mach, AfterbodyWaveDrag.LINEAR_THEORY_MACH);
				double d = w.dragArea(mach);
				double vacuum = 2 / (GAMMA * m * m) * annulus;
				double stagnation = AfterbodyWaveDrag.stagnationCp(m) * annulus;
				assertTrue(Double.isFinite(d), "seed " + seed + " M " + mach);
				assertTrue(d <= vacuum * (1 + 1e-12), "seed " + seed + " M " + mach + ": D/q " + d + " > vacuum " + vacuum);
				assertTrue(d >= -stagnation * (1 + 1e-12), "seed " + seed + " M " + mach + ": D/q " + d);
				worstRatio = Math.max(worstRatio, d / vacuum);
				worstNegative = Math.min(worstNegative, d / annulus);
				if (!Double.isNaN(prev)) {
					double step = Math.abs(d - prev) / scale;
					assertTrue(step <= 0.021, "seed " + seed + " M " + mach + ": step " + step);
					worstStep = Math.max(worstStep, step);
				}
				prev = d;
			}
		}
		TestLog.printf("afterbody wave drag over %d random afterbodies: max D/q over the vacuum limit %.3f, "
				+ "min C_D on the annulus %.3f, max step per 0.002 Mach %.4f of the stagnation-limit drag at M 1.2%n",
				n, worstRatio, worstNegative, worstStep);
	}

	/** The pressure-coefficient bounds against the tabulated normal-shock pitot ratio. */
	@Test
	void pressureBoundsHaveTheirTextbookValues() {
		// NACA Report 1135, Table II (normal shock): p02/p1 = 2.4075 at M 1.2 and 12.061 at M 3
		assertEquals((2.4075 - 1) / (0.7 * 1.44), AfterbodyWaveDrag.stagnationCp(1.2), 1e-3);
		assertEquals((12.061 - 1) / (0.7 * 9), AfterbodyWaveDrag.stagnationCp(3.0), 1e-3);
		assertEquals(-2 / (1.4 * 4), AfterbodyWaveDrag.vacuumCp(2.0), 1e-12);
	}
}
