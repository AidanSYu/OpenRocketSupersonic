package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Map;

import org.junit.jupiter.api.AfterEach;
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
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.SymmetricComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.ValidationLedger;

/**
 * External base-drag benchmark for the forebody-viscous base-drag law
 * ({@link AblationConfig#forebodyViscousBaseDrag}) and the model it replaces.
 * <p>
 * Data: Hart, "Effects of Stabilizing Fins and a Rear-Support Sting on the Base Pressures of a Body
 * of Revolution in Free Flight at Mach Numbers from 0.7 to 1.3", NACA RM L52E06 (1952), Fig. 8,
 * read here from the faired curves (grid 0.04 in CD_B, 0.1 in M; reading uncertainty +-0.005):
 * configuration A, the sting-free finless ogive-cylinder of fineness 11 (5 in diameter, 3.5-caliber
 * ogive), and configuration C, the same body with four 45-deg swept fins (root 8.38 in, tip 1.38 in,
 * exposed panel aspect ratio 1.43, 0.091 in thick, square trailing edges at the base). Flight Reynolds
 * number on body length 2.25e7 at M 0.8 (Fig. 5). Note: paper/data/csv/naca_rm_l52e06_base_drag.csv
 * reads the configuration A peak as 0.265; the faired curve is at 0.247 (one grid division is 0.04).
 * <p>
 * Also printed: NACA TN 3320 (RM-10, finned, boattailed base, Fig. 9 full-scale) base pressure on the
 * base area, from paper/data/csv/naca_tn_3320_rm10_base_pressure.csv.
 */
public class BaseDragForebodyViscousTest {

	private static final double INCH = 0.0254;
	private static final double HART_DIAMETER = 5.0 * INCH;
	private static final double HART_LENGTH = 55.0 * INCH;
	private static final double HART_RE_AT_M08 = 2.25e7;

	/** Hart RM L52E06 Fig. 8 faired curves: Mach, CD_B configuration A, CD_B configuration C (NaN: no data). */
	static final double[][] HART_FIG8 = {
			{ 0.70, 0.158, 0.121 },
			{ 0.80, 0.158, 0.121 },
			{ 0.85, 0.158, 0.121 },
			{ 0.90, 0.160, 0.125 },
			{ 0.95, 0.172, 0.140 },
			{ 1.00, 0.222, 0.180 },
			{ 1.05, 0.247, 0.218 },
			{ 1.10, 0.236, 0.212 },
			{ 1.15, 0.229, Double.NaN },
			{ 1.20, 0.228, Double.NaN },
			{ 1.25, 0.228, Double.NaN },
	};

	/** NACA TN 3320 Fig. 9 (full scale): Mach, |Cp_b| on the base area. */
	static final double[][] RM10_BASE = {
			{ 0.90, 0.030 }, { 1.00, 0.135 }, { 1.10, 0.100 }, { 1.20, 0.080 }, { 1.40, 0.080 },
			{ 1.60, 0.080 }, { 2.00, 0.090 }, { 2.50, 0.090 }, { 3.00, 0.090 },
	};

	@BeforeAll
	static void setup() {
		Injector injector = Guice.createInjector(new ServicesForTesting(), new PluginModule());
		Application.setInjector(injector);
	}

	@AfterEach
	void reset() {
		AblationConfig.reset();
	}

	static Rocket hartBody(boolean fins) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 3.5 * HART_DIAMETER, HART_DIAMETER / 2);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		BodyTube tube = new BodyTube(HART_LENGTH - 3.5 * HART_DIAMETER, HART_DIAMETER / 2, 0.002);
		tube.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(tube);
		if (fins) {
			double span = 6.98 * INCH;
			TrapezoidFinSet f = new TrapezoidFinSet(4, 8.38 * INCH, 1.38 * INCH, span, span);
			f.setThickness(0.091 * INCH);
			f.setCrossSection(FinSet.CrossSection.SQUARE);
			f.setFinish(ExternalComponent.Finish.POLISHED);
			f.setAxialMethod(AxialMethod.BOTTOM);
			f.setAxialOffset(0);
			tube.addChild(f);
		}
		rocket.enableEvents();
		return rocket;
	}

	/** Flight conditions at Mach m with Hart's flight Reynolds number (Re_L proportional to M, Fig. 5). */
	static FlightConditions hartConditions(FlightConfiguration config, double m) {
		FlightConditions fc = new FlightConditions(config);
		AtmosphericConditions sea = new AtmosphericConditions(288.15, 101325);
		double velocity = m * sea.getMachSpeed();
		double nuTarget = velocity * HART_LENGTH / (HART_RE_AT_M08 * m / 0.8);
		fc.setAtmosphericConditions(new AtmosphericConditions(288.15, 101325 * sea.getKinematicViscosity() / nuTarget));
		fc.setMach(m);
		fc.setAOA(0);
		return fc;
	}

	/** Body base CD of the aft body tube on the base area (base area = reference area here). */
	static double bodyBaseCd(Rocket rocket, double m) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();
		FlightConditions fc = hartConditions(config, m);
		Map<RocketComponent, AerodynamicForces> map = calc.getForceAnalysis(config, fc, new WarningSet());
		double base = 0;
		for (Map.Entry<RocketComponent, AerodynamicForces> e : map.entrySet()) {
			if (e.getKey() instanceof SymmetricComponent) {
				base += e.getValue().getBaseCD();
			}
		}
		return base;
	}

	/** Viscous forebody drag C_fB of Hart configuration A as computed by this code (body friction on the base area). */
	static double hartCfB(double m) {
		Rocket rocket = hartBody(false);
		FlightConfiguration config = rocket.getSelectedConfiguration();
		FlightConditions fc = hartConditions(config, m);
		AerodynamicForces f = new BarrowmanCalculator().getAerodynamicForces(config, fc, new WarningSet());
		return f.getFrictionCD();
	}

	@Test
	void hartReferenceCfB() {
		double cfb = hartCfB(0.8);
		TestLog.printf("Hart configuration A C_fB at M 0.8, Re_L 2.25e7: %.4f (constant %.4f)%n", cfb,
				BarrowmanDragCalculator.HART_REFERENCE_CFB);
		assertEquals(BarrowmanDragCalculator.HART_REFERENCE_CFB, cfb, 0.002,
				"HART_REFERENCE_CFB must be this code's C_fB of Hart configuration A");
	}

	@Test
	void hartFreeFlightBaseDrag() {
		Rocket a = hartBody(false);
		Rocket c = hartBody(true);
		StringBuilder sb = new StringBuilder("Hart RM L52E06 Fig. 8 base drag (on base area)\n");
		sb.append(String.format("%-6s %8s %8s %8s | %8s %8s %8s | %8s %8s%n", "Mach", "A_meas", "A_old", "A_new",
				"C_meas", "C_old", "C_new", "C/A_meas", "C/A_new"));
		double errA = 0, errC = 0;
		int nA = 0, nC = 0;
		for (double[] row : HART_FIG8) {
			double m = row[0];
			AblationConfig.reset();
			AblationConfig.forebodyViscousBaseDrag = false;
			AblationConfig.finFrictionAtMacReynolds = false;
			double aOld = bodyBaseCd(a, m), cOld = bodyBaseCd(c, m);
			// The law as intended: fin friction at the fin's own Reynolds number feeds C_fB.
			AblationConfig.forebodyViscousBaseDrag = true;
			AblationConfig.finFrictionAtMacReynolds = true;
			double aNew = bodyBaseCd(a, m), cNew = bodyBaseCd(c, m);
			AblationConfig.reset();
			sb.append(String.format("%-6.2f %8.3f %8.3f %8.3f | %8.3f %8.3f %8.3f | %8.2f %8.2f%n", m, row[1], aOld, aNew,
					row[2], cOld, cNew, row[2] / row[1], cNew / aNew));
			ValidationLedger.point("hart-forebody-viscous-finless", "M " + m, aNew, row[1]);
			if (!Double.isNaN(row[2])) {
				ValidationLedger.point("hart-forebody-viscous-finned", "M " + m, cNew, row[2]);
			}
			errA += Math.abs(aNew - row[1]) / row[1];
			nA++;
			if (!Double.isNaN(row[2])) {
				errC += Math.abs(cNew - row[2]) / row[2];
				nC++;
			}
		}
		sb.append(String.format("forebody-viscous law: MAPE configuration A %.1f%%, C %.1f%%%n", 100 * errA / nA,
				100 * errC / nC));
		TestLog.println(sb);
		// The new law is anchored to configuration A, so A tests the curve fit; C is the prediction.
		assertTrue(errA / nA < 0.06, "configuration A reproduced");
		assertTrue(errC / nC < 0.12, "configuration C (fins) predicted from the fins' skin friction");
	}

	/**
	 * Hart RM L52E06 total drag: Mach, CD configuration A (Fig. 9, finless; symbols read by eye) and
	 * configuration E (Fig. 10, faired; configuration C's fins plus a small rocket tail nut, whose
	 * effect Fig. 9 shows to be within the test accuracy on the finless body).
	 */
	static final double[][] HART_TOTAL = {
			{ 0.70, 0.228, 0.335 },
			{ 0.80, 0.228, 0.335 },
			{ 0.90, 0.232, 0.340 },
			{ 0.95, 0.250, 0.370 },
			{ 1.05, 0.385, 0.505 },
			{ 1.10, 0.385, 0.500 },
			{ 1.20, 0.378, 0.465 },
			{ 1.30, 0.370, 0.440 },
	};

	static double totalCd(Rocket rocket, double m) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		return new BarrowmanCalculator().getAerodynamicForces(config, hartConditions(config, m), new WarningSet())
				.getCD();
	}

	@Test
	void hartFreeFlightTotalDragPrinted() {
		Rocket a = hartBody(false);
		Rocket c = hartBody(true);
		StringBuilder sb = new StringBuilder("Hart RM L52E06 total drag (Figs. 9-10)\n");
		sb.append(String.format("%-6s %8s %8s %8s | %8s %8s %8s%n", "Mach", "A_meas", "A_old", "A_new", "E_meas",
				"C_old", "C_new"));
		for (double[] row : HART_TOTAL) {
			double m = row[0];
			AblationConfig.reset();
			double aOld = totalCd(a, m), cOld = totalCd(c, m);
			AblationConfig.forebodyViscousBaseDrag = true;
			AblationConfig.finFrictionAtMacReynolds = true;
			AblationConfig.slenderBodyPressureDrag = false;
			AblationConfig.railButtonBoundaryLayerImmersion = true;
			double aNew = totalCd(a, m), cNew = totalCd(c, m);
			AblationConfig.reset();
			sb.append(String.format("%-6.2f %8.3f %8.3f %8.3f | %8.3f %8.3f %8.3f%n", m, row[1], aOld, aNew, row[2], cOld,
					cNew));
		}
		TestLog.println(sb);
	}

	@Test
	void rm10BaseDragPrinted() {
		Rocket rm10 = NacaRm10FinnedBodyDragBenchmarkTest.makeNacaRm10FullScale();
		FlightConfiguration config = rm10.getSelectedConfiguration();
		double baseOverFrontal = Math.pow(0.184709 / 0.3048, 2);
		StringBuilder sb = new StringBuilder("NACA TN 3320 RM-10 base drag on the base area\n");
		sb.append(String.format("%-6s %8s %8s %8s%n", "Mach", "meas", "old", "new"));
		for (double[] row : RM10_BASE) {
			double[] v = new double[2];
			for (int k = 0; k < 2; k++) {
				AblationConfig.forebodyViscousBaseDrag = k == 1;
				FlightConditions fc = new FlightConditions(config);
				fc.setMach(row[0]);
				fc.setAOA(0);
				AerodynamicForces f = new BarrowmanCalculator().getAerodynamicForces(config, fc, new WarningSet());
				v[k] = f.getBaseCD() / baseOverFrontal;
			}
			AblationConfig.forebodyViscousBaseDrag = false;
			sb.append(String.format("%-6.2f %8.3f %8.3f %8.3f%n", row[0], row[1], v[0], v[1]));
		}
		TestLog.println(sb);
	}
}
