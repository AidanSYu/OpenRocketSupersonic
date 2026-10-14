package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;
import com.google.inject.Injector;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.models.atmosphere.AtmosphericConditions;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.ExternalComponent;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.TestLog;

/**
 * Transonic drag rise of thin swept fins against Welsh, "Results of a Flight Investigation to
 * Determine the Zero-Lift Drag Characteristics of a 60 deg Delta Wing with NACA 65-006 Airfoil
 * Section and Various Double-Wedge Sections at Mach Numbers from 0.7 to 1.6", NACA TN 3650 (1956)
 * (paper/data/pdf/Full-body hypersonic drag validation/NACA TN 3650.pdf).
 * <p>
 * Geometry, TN 3650 Fig. 1: body 5.00 in in diameter, ogival nose to station 17.5, base at
 * station 55.06; two delta panels with 60 deg leading-edge sweep, unswept trailing edge at
 * station 41.48, 26.49 in tip to tip, so each exposed panel has a 18.61 in root chord, a 10.75 in
 * span and 100 sq in of area (200 sq in exposed, the reference of the wing drag coefficient).
 * Symmetric double-wedge sections (maximum thickness at 50 % chord), t/c 0.06 and 0.03; ORP's
 * fins have a uniform thickness, taken as t/c times the mean aerodynamic chord.
 * <p>
 * Data, TN 3650 Fig. 6(a), wing plus wing-body interference drag on the exposed area, read from
 * the faired curves: 6 % section 0.0075 at M 0.7-0.9, 0.0095 at 0.95, 0.013 at 0.975, 0.019 at
 * 1.00 and 0.019-0.021 from 1.02 to 1.6; 3 % section (from M 1.1) 0.012 to 0.011. The rise of the
 * 6 % wing runs from M 0.92 to 1.00, where its supersonic level is reached.
 * <p>
 * What is gated is the shape: the wave drag at M 1.0 is at least 90 % of that at M 1.2 (it was 26 %
 * with the former blend, zero at M 0.9 to the full value at M 1.2) and at M 0.9 it is at most 30 %.
 * The level is not: ORP's linear-theory thickness drag for a subsonic leading edge,
 * K (t/c)^2 cot(Lambda_LE) (DATCOM Eq. 4.1.5.1-l), gives 0.0081 for the 6 % wing at M 1.2-1.6,
 * about 60 % of the measured increment over the subsonic level (0.012-0.013) and of Puckett and
 * Stewart's delta-wing theory plotted in the report. Its friction, 0.004, is also below the
 * report's 0.006 estimate.
 */
public class NacaTn3650TransonicFinDragTest {
	static final double IN = 0.0254;

	@BeforeAll
	static void setup() {
		Injector injector = Guice.createInjector(new ServicesForTesting(), new PluginModule());
		Application.setInjector(injector);
	}

	static Rocket vehicle(double tc, boolean wings) {
		Rocket rocket = new Rocket();
		rocket.setPerfectFinish(true);
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 17.5 * IN, 2.5 * IN);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		BodyTube body = new BodyTube((55.063 - 17.5) * IN, 2.5 * IN, 0.002);
		body.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(body);
		if (wings) {
			double root = 18.61 * IN;
			double span = 10.745 * IN;
			TrapezoidFinSet w = new TrapezoidFinSet(2, root, 0.0, root, span);
			w.setThickness(tc * 2.0 / 3.0 * root);
			w.setCrossSection(FinSet.CrossSection.HEXAGONAL);
			w.setFinish(ExternalComponent.Finish.POLISHED);
			w.setAxialMethod(AxialMethod.TOP);
			w.setAxialOffset((41.48 - 18.61 - 17.5) * IN);
			body.addChild(w);
		}
		rocket.enableEvents();
		return rocket;
	}

	/** {total, pressure} drag increment of the wings on the 200 sq in exposed area. */
	static double[] wingDrag(double tc, double mach) {
		double sref = Math.PI * 2.5 * 2.5;
		// TN 3650 Fig. 3: Reynolds number on the 15.25 in MAC, 3.5e6 at M 0.61 to 14.2e6 at M 1.75
		double reMac = 3.5e6 + (mach - 0.61) / (1.75 - 0.61) * (14.2e6 - 3.5e6);
		double[] out = new double[2];
		double[] sign = { 1, -1 };
		boolean[] withWings = { true, false };
		for (int k = 0; k < 2; k++) {
			Rocket r = vehicle(tc, withWings[k]);
			FlightConditions fc = new FlightConditions(r.getSelectedConfiguration());
			AtmosphericConditions probe = new AtmosphericConditions(260, 101325);
			double re0 = mach * probe.getMachSpeed() * 15.25 * IN / probe.getKinematicViscosity();
			fc.setAtmosphericConditions(new AtmosphericConditions(260, 101325 * reMac / re0));
			fc.setMach(mach);
			fc.setAOA(0);
			AerodynamicForces f = new BarrowmanCalculator().getAerodynamicForces(r.getSelectedConfiguration(), fc,
					new WarningSet());
			out[0] += sign[k] * f.getCD() * sref / 200.0;
			out[1] += sign[k] * f.getPressureCD() * sref / 200.0;
		}
		return out;
	}

	@Test
	void waveDragIsDevelopedAtMachOne() {
		double[][] data6 = { { 0.90, 0.0075 }, { 0.95, 0.0095 }, { 0.975, 0.013 }, { 1.00, 0.019 }, { 1.05, 0.020 },
				{ 1.20, 0.0195 }, { 1.40, 0.0195 }, { 1.60, 0.021 } };
		StringBuilder sb = new StringBuilder("TN 3650 6% double-wedge delta, wing drag on 200 sq in\n");
		for (double[] row : data6) {
			double[] d = wingDrag(0.06, row[0]);
			sb.append(String.format("M %.3f  data %.4f  ORP total %.4f (wave %.4f)%n", row[0], row[1], d[0], d[1]));
		}
		TestLog.println(sb);
		for (double tc : new double[] { 0.06, 0.03 }) {
			double w09 = wingDrag(tc, 0.90)[1];
			double w10 = wingDrag(tc, 1.00)[1];
			double w12 = wingDrag(tc, 1.20)[1];
			TestLog.printf("TN 3650 t/c %.2f wave drag: M 0.9 %.4f, M 1.0 %.4f, M 1.2 %.4f%n", tc, w09, w10, w12);
			assertTrue(w10 >= 0.9 * w12, "wave drag at M 1.0 should be developed (t/c " + tc + ")");
			assertTrue(w09 <= 0.3 * w12, "wave drag at M 0.9 should be small (t/c " + tc + ")");
		}
	}
}
