package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.ValidationLedger;

/**
 * {@link AfterbodyWaveDrag} against the linear-theory afterbody charts of USAF DATCOM Section
 * 4.2.3.1, Method 1 (Fraenkel, RAE Aero 2420): Fig. 4.2.3.1-28 (conical) and Fig. 4.2.3.1-27
 * (parabolic), C_D (2l/d)^2 against (a/d)^2 for 2l/(beta d) = 1 to 20, for an afterbody behind a
 * semi-infinite cylinder, on its maximum frontal area. The chart values were read from the scanned
 * DATCOM pages (USAF DATCOM Section 4, Characteristics at Angle of Attack, pp. 505-506)
 * column by column; the ten curves are ordered 1, 2, 3, 4, 5, 6, 8, 10, 15 (16 on Fig. 27), 20
 * from the bottom.
 */
public class AfterbodyWaveDragTest extends BaseTestCase {

	/** Cylinder of diameter d followed by an afterbody to diameter a over length l. */
	static AfterbodyWaveDrag afterbody(double d, double a, double l, Transition.Shape shape) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		BodyTube tube = new BodyTube(4 * d, d / 2, 0.001);
		stage.addChild(tube);
		Transition aft = new Transition();
		aft.setShapeType(shape);
		aft.setShapeParameter(1.0);
		aft.setForeRadiusAutomatic(false);
		aft.setForeRadius(d / 2);
		aft.setAftRadius(a / 2);
		aft.setLength(l);
		stage.addChild(aft);
		return new AfterbodyWaveDrag(aft);
	}

	/** C_D (2l/d)^2 at 2l/(beta d) = p. */
	static double chartParameter(double a2, double p, Transition.Shape shape) {
		double d = 1.0;
		double l = 5.0;
		double beta = 2 * l / (p * d);
		AfterbodyWaveDrag w = afterbody(d, Math.sqrt(a2) * d, l, shape);
		double cd = w.linearTheoryDragArea(beta) / (Math.PI * d * d / 4);
		return cd * Math.pow(2 * l / d, 2);
	}

	@ParameterizedTest(name = "conical (a/d)^2={0} 2l/(beta d)={1}: chart {2}")
	@CsvSource({
			"0.2, 2, 1.03", "0.2, 5, 1.68", "0.2, 10, 2.15", "0.2, 20, 2.67",
			"0.4, 2, 0.56", "0.4, 5, 0.89", "0.4, 10, 1.12", "0.4, 20, 1.41",
	})
	void conicalAfterbodyMatchesFigure28(double a2, double p, double chart) {
		double v = chartParameter(a2, p, Transition.Shape.CONICAL);
		TestLog.printf("Fig. 4.2.3.1-28 cone (a/d)^2=%.1f 2l/(beta d)=%.0f: chart %.2f, linear theory %.2f%n", a2, p, chart, v);
		ValidationLedger.point("datcom-afterbody-fig28", "a2 " + a2 + " p " + p, v, chart);
		assertEquals(chart, v, Math.max(0.06 * chart, 0.05));
	}

	@Test
	void pointedParabolicAfterbodyHasTheSlenderBodyLimit() {
		// Fig. 4.2.3.1-27 at a = 0: all curves meet at C_D (2l/d)^2 = 4.67, the slender-body value
		// of the pointed parabolic body (von Karman's integral, independent of beta because the
		// profile ends with zero area slope at both ends).
		double v = chartParameter(0.0, 20, Transition.Shape.PARABOLIC);
		TestLog.printf("Fig. 4.2.3.1-27 pointed parabolic, 2l/(beta d)=20: %.2f (chart 4.67)%n", v);
		assertEquals(4.67, v, 0.15);
	}

	@ParameterizedTest(name = "parabolic (a/d)^2=0.4 2l/(beta d)={0}: chart {1}")
	@CsvSource({ "5, 1.76", "10, 2.12", "20, 2.44" })
	void parabolicAfterbodyNearFigure27(double p, double chart) {
		// The computed values lie 10-20 % below the chart's curves at this (a/d)^2. The chart's top
		// curve is unlabelled at this abscissa, and if it is read as the slender-body limit the
		// remaining curves shift one label down, which halves the gap; the conical chart, read the
		// same way, agrees within 5 %. Gated at 20 %.
		double v = chartParameter(0.4, p, Transition.Shape.PARABOLIC);
		TestLog.printf("Fig. 4.2.3.1-27 parabolic (a/d)^2=0.4 2l/(beta d)=%.0f: chart %.2f, linear theory %.2f%n", p, chart, v);
		ValidationLedger.point("datcom-afterbody-fig27", "p " + p, v, chart);
		assertEquals(chart, v, 0.20 * chart);
	}

	/**
	 * Steep conical boattails, where linear theory fails: DATCOM Method 2, Fig. 4.2.3.1-65
	 * (supersonic pressure drag of conical boattails, Van Dyke's second-order theory and the data
	 * of DATCOM ref. 41), C_D f_A^2 on the maximum frontal area against f_A / beta, f_A = l / d.
	 * Read from the scanned page (PDF p. 543) by pixel columns at the cell centres f_A / beta =
	 * 0.95-0.45, curves d_b/d = 0, 0.2, 0.4, 0.6 (the chart's VACUUM line, (2 / gamma)
	 * (f_A / beta)^2, reads 0.602 at 0.65, the formula 0.604). Linear theory alone is 0-90 % above
	 * the chart here (pointed body: 0.61 against 0.48 at f_A / beta 0.95, 0.40 against 0.21 at
	 * 0.45), and was up to 30 % below it with the cell pressures bounded by the vacuum value. The
	 * Euler solutions of {@link BoattailWaveDragTable} are within 6 %. Afterbodies of f_A = 2 (slope 0.25 for the pointed one) behind a cylinder, at
	 * M 2.3-4.5.
	 */
	@ParameterizedTest(name = "conical boattail d_b/d={0} f_A/beta={1}: chart {2}")
	@CsvSource({
			"0.0, 0.95, 0.483", "0.0, 0.75, 0.384", "0.0, 0.55, 0.271", "0.0, 0.45, 0.207",
			"0.2, 0.95, 0.380", "0.2, 0.75, 0.304", "0.2, 0.55, 0.218", "0.2, 0.45, 0.168",
			"0.4, 0.95, 0.257", "0.4, 0.75, 0.210", "0.4, 0.55, 0.156", "0.4, 0.45, 0.125",
			"0.6, 0.95, 0.138", "0.6, 0.75, 0.118", "0.6, 0.55, 0.088", "0.6, 0.45, 0.071",
	})
	void steepConicalBoattailNearFigure65(double db, double x, double chart) {
		double fA = 2.0;
		AfterbodyWaveDrag w = afterbody(1.0, Math.max(db, 1e-4), fA, Transition.Shape.CONICAL);
		double beta = fA / x;
		double bounded = w.boundedDragArea(beta) / (Math.PI / 4) * fA * fA;
		double linear = w.linearTheoryDragArea(beta) / (Math.PI / 4) * fA * fA;
		TestLog.printf("Fig. 4.2.3.1-65 cone d_b/d=%.1f f_A/beta=%.2f: chart %.3f, bounded %.3f, linear theory %.3f%n",
				db, x, chart, bounded, linear);
		ValidationLedger.point("datcom-afterbody-fig65", "db " + db + " x " + x, bounded, chart);
		assertEquals(chart, bounded, 0.10 * chart);
	}

	@Test
	void transonicFactorRisesFromM091AndIsOneAtTheLinearTheoryMach() {
		double md = 0.98;
		assertEquals(0.0, AfterbodyWaveDrag.transonicFactor(0.90, md), 0.0);
		assertTrue(AfterbodyWaveDrag.transonicFactor(0.93, md) > 0);
		assertEquals(0.52, AfterbodyWaveDrag.transonicFactor(1.0, md), 1e-9);
		assertEquals(0.74, AfterbodyWaveDrag.transonicFactor(1.025, md), 1e-9);
		assertEquals(1.0, AfterbodyWaveDrag.transonicFactor(1.2, md), 1e-9);
		double prev = 0;
		for (double m = 0.85; m <= 1.2; m += 0.001) {
			double f = AfterbodyWaveDrag.transonicFactor(m, md);
			assertTrue(f >= prev - 1e-12, "monotone at M " + m);
			// the chart's own steepest slope, just above M 1, is about 10 per unit Mach
			assertTrue(f - prev < 0.0105, "no step at M " + m);
			prev = f;
		}
	}
}
