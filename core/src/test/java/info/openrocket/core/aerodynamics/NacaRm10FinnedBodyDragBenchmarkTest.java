package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.models.atmosphere.AtmosphericConditions;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.ExternalComponent;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FreeformFinSet;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.ValidationLedger;

/**
 * Benchmark: ORP total and fore drag vs the NACA TN 3320 free-flight measurements of the
 * fin-stabilized NACA RM-10 parabolic body of revolution.
 * <p>
 * Source: Jackson, H.H., Rumsey, C.B., and Chauvin, L.T., "Flight Measurements of Drag and Base
 * Pressure of a Fin-Stabilized Parabolic Body of Revolution (NACA RM-10) at Different Reynolds
 * Numbers and at Mach Numbers from 0.9 to 3.3," NACA TN 3320, 1954 (NTRS 19930084086). Full-scale models, Doppler radar and telemeter, decelerating
 * flight after burnout; CDT on the body's maximum frontal area (0.785 sq ft).
 * <p>
 * <b>Geometry, TN 3320 Fig. 1 (full scale).</b> Parabolic-arc body Y = 6.000 - 0.0007407 X^2 in, X
 * from the maximum at station 90, cut off at station 146.5 (Y = 3.636); in ORP a PARABOLIC nose
 * (K = 1) of 90 in and the same parabola as a PARABOLIC transition from 6.0 to 3.636 in over
 * 56.5 in. Four untapered fins: leading edge at station 129 on the body, swept 60 deg, chord 9.07 in
 * normal to the leading edge (18.14 in streamwise), circular-arc section 10 % thick normal to the
 * leading edge (5 % streamwise, 0.907 in), tips at 17.94 in radius (35.88 in tip to tip). The
 * fins are AIRFOIL with a zero leading-edge radius (a sharp biconvex) on the afterbody.
 * <p>
 * The geometry used here until 2026-10 (a POWER-0.5 paraboloid nose, a conical afterbody and
 * tapered HEXAGONAL fins with about 30 % too little area) did not represent the test vehicle, so
 * its 10 % MAPE was not a validation.
 * <p>
 * <b>Conditions.</b> Reynolds number on body length from TN 3320 Fig. 4: models 1-3 up to M 2.6,
 * the boosted model 4 above (whose data carry the curve beyond M 2.6). Static temperature 250 K.
 * <p>
 * <b>Measured base drag.</b> TN 3320 Fig. 9 (paper/data/csv/naca_tn_3320_rm10_base_pressure.csv)
 * gives the base pressure, so the measured fore drag CDT - CDB isolates the drag ahead of the base,
 * which is where the transonic wave drag of the body and fins lives. ORP's base drag on this
 * vehicle is far too high subsonically and transonically (0.07-0.09 against the measured
 * 0.01-0.05 on the frontal area): the long parabolic boattail relieves the base pressure much more
 * than the model's boattail factor allows, and the finned-base augmentation adds to it. That is
 * a base-drag question; the fore drag is gated here, the total printed.
 */
public class NacaRm10FinnedBodyDragBenchmarkTest {

	static final double IN = 0.0254;
	static final double BODY_LENGTH = 146.5 * IN;

	/** Fore-drag gate: mean absolute error over M 0.95-3.0, percent. */
	private static final double FORE_DRAG_MAPE_GATE_PCT = 10.0;

	@BeforeAll
	static void setup() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		Injector injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	/** The full-scale NACA RM-10 of TN 3320 Fig. 1. */
	static Rocket makeNacaRm10FullScale() {
		Rocket rocket = new Rocket();
		rocket.setName("NACA RM-10 (NACA TN 3320, full-scale)");
		rocket.setPerfectFinish(true);
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.PARABOLIC, 90 * IN, 6.0 * IN);
		nose.setShapeParameter(1.0);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		Transition aft = new Transition();
		aft.setShapeType(Transition.Shape.PARABOLIC);
		aft.setShapeParameter(1.0);
		aft.setForeRadiusAutomatic(false);
		aft.setForeRadius(6.0 * IN);
		aft.setAftRadius(3.636 * IN);
		aft.setLength(56.5 * IN);
		aft.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(aft);
		double chord = 9.07 / Math.cos(Math.toRadians(60)) * IN;
		double span = (17.94 - 4.873) * IN;
		TrapezoidFinSet fins = new TrapezoidFinSet(4, chord, chord, span * Math.tan(Math.toRadians(60)), span);
		fins.setThickness(0.907 * IN);
		fins.setCrossSection(FinSet.CrossSection.AIRFOIL);
		fins.setLeadingEdgeRadius(0);
		fins.setFinish(ExternalComponent.Finish.POLISHED);
		FreeformFinSet onAfterbody = FreeformFinSet.convertFinSet(fins);
		onAfterbody.setAxialMethod(AxialMethod.TOP);
		onAfterbody.setAxialOffset((129 - 90) * IN);
		aft.addChild(onAfterbody);
		rocket.enableEvents();
		return rocket;
	}

	/** TN 3320 Fig. 4, Reynolds number on body length: models 1-3 (to M 2.6) and model 4. */
	private static final double[][] REYNOLDS_MODELS_1_3 = {
			{ 0.8, 33e6 }, { 1.0, 46e6 }, { 1.2, 60e6 }, { 1.4, 76e6 }, { 1.6, 93e6 }, { 1.8, 112e6 },
			{ 2.0, 133e6 }, { 2.2, 155e6 }, { 2.4, 180e6 }, { 2.6, 205e6 } };
	private static final double[][] REYNOLDS_MODEL_4 = {
			{ 2.6, 92e6 }, { 2.8, 115e6 }, { 3.0, 138e6 }, { 3.3, 170e6 } };

	static double reynolds(double mach) {
		double[][] t = mach <= 2.6 ? REYNOLDS_MODELS_1_3 : REYNOLDS_MODEL_4;
		if (mach <= t[0][0]) {
			return t[0][1];
		}
		for (int i = 0; i < t.length - 1; i++) {
			if (mach <= t[i + 1][0]) {
				double w = (mach - t[i][0]) / (t[i + 1][0] - t[i][0]);
				return t[i][1] + w * (t[i + 1][1] - t[i][1]);
			}
		}
		return t[t.length - 1][1];
	}

	/** {total, base, fore = total - base} at the TN 3320 flight Reynolds number. */
	static double[] cd(double mach) {
		Rocket rocket = makeNacaRm10FullScale();
		var config = rocket.getSelectedConfiguration();
		double t = 250.0;
		AtmosphericConditions probe = new AtmosphericConditions(t, 101325);
		double re0 = mach * probe.getMachSpeed() * BODY_LENGTH / probe.getKinematicViscosity();
		FlightConditions fc = new FlightConditions(config);
		fc.setAtmosphericConditions(new AtmosphericConditions(t, 101325 * reynolds(mach) / re0));
		fc.setMach(mach);
		fc.setAOA(0);
		AerodynamicForces f = new BarrowmanCalculator().getAerodynamicForces(config, fc, new WarningSet());
		return new double[] { f.getCD(), f.getBaseCD(), f.getCD() - f.getBaseCD() };
	}

	/**
	 * Mach, CDT (Fig. 7 mean curve, full scale, paper/data/csv/NACA_TN_3320_RM10_cdt.csv) and base
	 * drag on the frontal area (Fig. 9: -Pb x A_base / A_max, A_base / A_max = 0.367).
	 */
	private static final double[][] FULL_SCALE = {
			{ 0.95, 0.180, 0.0220 }, { 1.00, 0.250, 0.0496 }, { 1.04, 0.260, 0.0451 }, { 1.10, 0.255, 0.0367 },
			{ 1.20, 0.245, 0.0294 }, { 1.30, 0.240, 0.0294 }, { 1.40, 0.235, 0.0294 }, { 1.50, 0.230, 0.0294 },
			{ 1.60, 0.227, 0.0294 }, { 1.80, 0.220, 0.0312 }, { 2.00, 0.215, 0.0330 }, { 2.20, 0.213, 0.0330 },
			{ 2.50, 0.210, 0.0330 }, { 2.70, 0.205, 0.0330 }, { 2.90, 0.195, 0.0330 }, { 3.00, 0.190, 0.0330 },
	};

	@Test
	void foreDragMatchesFlight() {
		StringBuilder sb = new StringBuilder("=== NACA RM-10 (TN 3320 full scale, Fig. 1 geometry) ===\n");
		sb.append(String.format("%-6s %8s %8s %8s | %8s %8s %8s | %7s%n", "Mach", "CDT", "CDB", "fore", "ORP CD",
				"ORP CDB", "ORP fore", "fore %"));
		double sum = 0;
		for (double[] row : FULL_SCALE) {
			double[] orp = cd(row[0]);
			double fore = row[1] - row[2];
			ValidationLedger.point("rm10-tn3320-fore-drag", "M " + row[0], orp[2], fore);
			double err = (orp[2] - fore) / fore * 100;
			sum += Math.abs(err);
			sb.append(String.format("%-6.2f %8.3f %8.4f %8.3f | %8.3f %8.4f %8.3f | %+6.1f%n", row[0], row[1], row[2],
					fore, orp[0], orp[1], orp[2], err));
		}
		double mape = sum / FULL_SCALE.length;
		sb.append(String.format("fore-drag MAPE %.1f%% (gate %.0f%%)", mape, FORE_DRAG_MAPE_GATE_PCT));
		TestLog.println(sb);
		assertTrue(mape <= FORE_DRAG_MAPE_GATE_PCT, String.format("RM-10 fore-drag MAPE %.1f%%", mape));
	}

	/**
	 * The transonic drag rise ahead of the base: TN 3320 measures the fore drag at 0.20 at M 1.00
	 * and 0.215 at M 1.04 against 0.216 at M 1.2, i.e. the wave drag is fully developed by M 1.04.
	 * The former fin wave-drag blend (zero at M 0.9 to its supersonic value at M 1.2) left ORP 35 %
	 * and 26 % short at these two points.
	 */
	@Test
	void transonicForeDragRiseIsCompleteByMach104() {
		for (double[] row : new double[][] { { 1.00, 0.250, 0.0496 }, { 1.04, 0.260, 0.0451 } }) {
			double fore = row[1] - row[2];
			double orp = cd(row[0])[2];
			TestLog.printf("RM-10 fore drag M %.2f: TN 3320 %.3f, ORP %.3f%n", row[0], fore, orp);
			assertEquals(fore, orp, 0.10 * fore, "fore drag at M " + row[0]);
		}
	}

	@Test
	void testSupersonicDragDecline() {
		// TN 3320: "mean CDT curve ... gradually decreases to 0.21 at Mach 2.5 and then decreases more
		// rapidly to 0.17 at Mach 3.3"
		double cd15 = cd(1.5)[0];
		double cd25 = cd(2.5)[0];
		double cd33 = cd(3.3)[0];
		TestLog.printf("NACA RM-10 trend: CD(1.5)=%.3f CD(2.5)=%.3f CD(3.3)=%.3f%n", cd15, cd25, cd33);
		assertTrue(cd15 > cd25);
		assertTrue(cd25 > cd33);
	}

	@Test
	void testTransonicPeakOrdering() {
		// TN 3320 states peak CDT = 0.26 at M = 1.04 (full-scale), above the 0.215 at M = 2.
		double cdPeak = cd(1.04)[0];
		double cd2 = cd(2.0)[0];
		TestLog.printf("NACA RM-10 peak check: CD(1.04)=%.3f CD(2.0)=%.3f%n", cdPeak, cd2);
		assertTrue(cdPeak > cd2, String.format("CD(1.04)=%.3f !> CD(2.0)=%.3f", cdPeak, cd2));
	}
}
