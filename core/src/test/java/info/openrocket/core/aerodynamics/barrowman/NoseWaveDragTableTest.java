package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.rocketcomponent.Transition.Shape;

/**
 * Interpolation in the Euler nose drag table. Its agreement with measured nose drag is gated by
 * {@code NacaRmA52H28BenchmarkTest}; the solver itself by scripts/numerical-wind-tunnel/verify_cones.py.
 */
public class NoseWaveDragTableTest {

	private static final Shape[] SHAPES = { Shape.CONICAL, Shape.OGIVE, Shape.HAACK, Shape.POWER, Shape.PARABOLIC,
			Shape.ELLIPSOID };

	@Test
	void familiesMeetAtTheCone() {
		for (double f : new double[] { 0.7, 3, 5.5, 14 }) {
			for (double m : new double[] { 0.8, 1.1, 2.2, 7 }) {
				double cone = NoseWaveDragTable.dragCoefficient(Shape.CONICAL, 0, f, m);
				assertEquals(cone, NoseWaveDragTable.dragCoefficient(Shape.OGIVE, 0, f, m), 1e-12);
				assertEquals(cone, NoseWaveDragTable.dragCoefficient(Shape.PARABOLIC, 0, f, m), 1e-12);
				assertEquals(cone, NoseWaveDragTable.dragCoefficient(Shape.POWER, 1, f, m), 1e-12);
			}
		}
	}

	@Test
	void vanishingLengthIsAFlatFace() {
		for (Shape s : SHAPES) {
			assertEquals(BarrowmanCalculator.calculateStagnationCD(2.0),
					NoseWaveDragTable.dragCoefficient(s, 0.5, 0, 2.0), 1e-12, s.name());
		}
	}

	@Test
	void continuousAndPositiveEverywhere() {
		for (Shape s : SHAPES) {
			double pMax = s == Shape.HAACK ? 1.0 / 3 : 1;
			for (double p = 0; p <= pMax + 1e-9; p += pMax / 8) {
				for (double f : new double[] { 0.2, 0.5, 1.3, 4, 10, 18 }) {
					double prev = NoseWaveDragTable.dragCoefficient(s, p, f, 0.8);
					for (double m = 0.8; m <= 12; m += 0.002) {
						double cd = NoseWaveDragTable.dragCoefficient(s, p, f, m);
						assertTrue(cd > 0 && cd < 2, s + " " + p + " f " + f + " M " + m + ": " + cd);
						assertEquals(prev, cd, 0.02, s + " " + p + " f " + f + " M " + m);
						prev = cd;
					}
				}
			}
		}
	}

	@Test
	void slenderNosesHaveLessDrag() {
		for (Shape s : SHAPES) {
			for (double m : new double[] { 1.2, 2, 5 }) {
				double prev = Double.POSITIVE_INFINITY;
				for (double f = 0.25; f <= 15; f *= 1.2) {
					double cd = NoseWaveDragTable.dragCoefficient(s, 0.5, f, m);
					assertTrue(cd < prev, s + " f " + f + " M " + m);
					prev = cd;
				}
			}
		}
	}
}
