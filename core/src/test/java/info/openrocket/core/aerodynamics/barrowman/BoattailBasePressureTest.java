package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Locale;

import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.BarrowmanDragCalculator;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.ValidationLedger;

/**
 * Base pressure behind boattails against the measured points of Love, NACA RM L53C02 (1953): Fig. 23 (M 2.9)
 * and Fig. 25(b) (M 3.24), conical boattails 2.0 in long on a 1.97 in body; Fig. 24 (M 1.91), conical
 * boattails cut at 0.506 and 0.704 of the body diameter. Points in
 * paper/data/csv/love_rm_l53c02_boattail_base_points.csv, read to +-0.003. Nothing is fitted to them: the
 * wake closure angle is that of the straight-base law (Fig. 21 of the same report). The RM-10 points of
 * Fig. 26 are covered by {@code NacaReport1160Rm10ComponentDragTest}.
 */
public class BoattailBasePressureTest extends BaseTestCase {

	/** {Mach, boattail angle (deg), base / body diameter, measured -Cp_b} */
	private static final double[][] LOVE = {
			{ 2.90, 2.5, 0.911, 0.104 }, { 2.90, 5, 0.822, 0.094 }, { 2.90, 10, 0.642, 0.073 }, { 2.90, 15, 0.456, 0.065 },
			{ 3.24, 2.5, 0.911, 0.087 }, { 3.24, 5, 0.822, 0.078 }, { 3.24, 10, 0.642, 0.062 }, { 3.24, 15, 0.456, 0.055 },
			{ 1.91, 5.6, 0.506, 0.080 }, { 1.91, 7.05, 0.506, 0.058 }, { 1.91, 9.35, 0.506, 0.034 },
			{ 1.91, 5.65, 0.704, 0.083 }, { 1.91, 7.05, 0.704, 0.090 }, { 1.91, 9.35, 0.704, 0.089 },
	};

	private static Transition boattail(double angleDeg, double diameterRatio) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		double r = 0.025;
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 6 * r, r));
		stage.addChild(new BodyTube(6 * r, r, 0.001));
		Transition t = new Transition();
		t.setShapeType(Transition.Shape.CONICAL);
		t.setForeRadius(r);
		t.setAftRadius(r * diameterRatio);
		t.setLength(r * (1 - diameterRatio) / Math.tan(Math.toRadians(angleDeg)));
		stage.addChild(t);
		return t;
	}

	@Test
	void lovesBoattailedBases() {
		double sum = 0;
		ValidationLedger.begin("love-boattail-base");
		for (double[] p : LOVE) {
			double cylinder = BarrowmanDragCalculator.calculateBaseCD(p[0]);
			double model = cylinder * new BoattailBasePressure(boattail(p[1], p[2]), BarrowmanDragCalculator::calculateBaseCD).ratio(p[0]);
			double err = model / p[3] - 1;
			sum += Math.abs(err);
			ValidationLedger.point("love-boattail-base", String.format(Locale.ROOT, "M %.2f beta %.2f db/D %.3f", p[0], p[1], p[2]), model, p[3]);
			TestLog.printf(Locale.ROOT, "Love M %.2f beta %5.2f db/D %.3f: -Cp_b %.4f, measured %.4f (%+.0f%%)%n", p[0], p[1], p[2], model, p[3], 100 * err);
		}
		double mean = sum / LOVE.length;
		TestLog.printf(Locale.ROOT, "mean |error| %.1f%%%n", 100 * mean);
		assertTrue(mean < 0.20, "mean |error| " + mean);
	}

	@Test
	void straightAndSeparatedBasesKeepTheCylinderValue() {
		assertEquals(1.0, BoattailBasePressure.ratio(2.0, 0, 0, BarrowmanDragCalculator::calculateBaseCD), 0);
		assertEquals(1.0, BoattailBasePressure.ratio(2.0, -0.05, Math.toRadians(30), BarrowmanDragCalculator::calculateBaseCD), 1e-12);
		// A vanishing boattail in undisturbed flow recovers the cylinder law
		assertEquals(1.0, BoattailBasePressure.ratio(2.0, 0, 1e-6, BarrowmanDragCalculator::calculateBaseCD), 1e-4);
	}

	@Test
	void ratioIsBoundedAndContinuous() {
		for (double angle = 1; angle < 60; angle += 3) {
			for (double ratio : new double[] { 0.3, 0.6, 0.9 }) {
				BoattailBasePressure b = new BoattailBasePressure(boattail(angle, ratio), BarrowmanDragCalculator::calculateBaseCD);
				double previous = b.ratio(1.2);
				for (double m = 1.2; m < 11; m += 0.01) {
					double r = b.ratio(m);
					assertTrue(r >= 0 && r <= 1, "ratio " + r);
					assertEquals(previous, r, 0.05, "jump at M " + m + " angle " + angle);
					previous = r;
				}
			}
		}
	}
}
