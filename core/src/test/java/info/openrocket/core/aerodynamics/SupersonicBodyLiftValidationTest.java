package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.models.atmosphere.AtmosphericConditions;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.ExternalComponent;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.ValidationLedger;

/**
 * Supersonic normal force of finless cone-cylinders, the body part of a finned rocket's lift,
 * through the whole calculator (DATCOM nose-cylinder lift of
 * {@code NoseCylinderSupersonicLift} plus Jorgensen's viscous crossflow).
 * <p>
 * This isolates body lift from fin lift. It was checked because the Basic Finner's range CNa
 * (ADA636861) is 10-11 % above the zero-alpha model at M 3.7-4.3; the body is not the main
 * cause: on the cone-cylinders whose nose is the Basic Finner's (10 deg cone, f_N = 2.84) the
 * model is 1-7 % below the data at M 3-4 for f_A = 5-9, which is 1-2 % of the Basic Finner's
 * total CNa. The main cause is the yaw level of the range reductions (see
 * StaticMarginValidationTest#basicFinnerNormalForceAtTheRangeYawLevelMatchesRangeData).
 */
public class SupersonicBodyLiftValidationTest {

	@BeforeAll
	static void setup() {
		Application.setInjector(Guice.createInjector(new ServicesForTesting(), new PluginModule()));
	}

	/**
	 * Cone-cylinder test CNa per radian (on the cylinder area) from DATCOM Table 4.2.1.1-B
	 * ("Supersonic normal-force-curve slope of cone-cylinder and ogive-cylinder bodies, data
	 * summary and substantiation", pp. 4.2.1.1-13 and -14, test column): references 28
	 * (f_N = 2.84, the Basic Finner nose), 13 (f_N = 3, 5, 7) and 29. {M, f_N, f_A, CNa}.
	 * DATCOM's own method has 5.9 % mean error on the cone-cylinder rows.
	 */
	static final double[][] DATCOM_CONE_CYLINDERS = {
			{ 1.36, 2.84, 0, 1.79 }, { 1.36, 2.84, 0.24, 1.95 }, { 1.36, 2.84, 0.5, 2.17 },
			{ 1.36, 2.84, 0.75, 2.34 }, { 1.36, 2.84, 1.66, 2.58 }, { 1.36, 2.84, 2.0, 2.60 },
			{ 1.36, 2.84, 3.0, 2.58 }, { 1.36, 2.84, 4.0, 2.45 },
			{ 1.72, 2.84, 0, 1.78 }, { 1.72, 2.84, 0.5, 2.22 }, { 1.72, 2.84, 0.75, 2.38 },
			{ 1.72, 2.84, 1.66, 2.61 }, { 1.72, 2.84, 3.0, 2.60 }, { 1.72, 2.84, 5.0, 2.58 },
			{ 3.02, 2.84, 0, 1.83 }, { 3.02, 2.84, 1.66, 2.75 }, { 3.02, 2.84, 5, 3.27 },
			{ 3.02, 2.84, 7, 3.27 }, { 3.02, 2.84, 9, 3.20 },
			{ 3.55, 2.84, 0, 1.91 }, { 3.55, 2.84, 0.24, 1.99 }, { 3.55, 2.84, 1.66, 2.76 },
			{ 3.55, 2.84, 4, 3.19 }, { 3.55, 2.84, 5, 3.28 }, { 3.55, 2.84, 7, 3.43 }, { 3.55, 2.84, 9, 3.50 },
			{ 4.00, 2.84, 0, 1.83 }, { 4.00, 2.84, 0.75, 2.23 }, { 4.00, 2.84, 2, 2.69 },
			{ 4.00, 2.84, 3, 2.98 }, { 4.00, 2.84, 7, 3.32 },
			{ 3.01, 3, 2, 2.82 }, { 3.01, 3, 4, 2.89 }, { 3.01, 3, 7, 3.10 },
			{ 3.01, 5, 0, 1.89 }, { 3.01, 5, 2, 2.42 }, { 3.01, 5, 5, 2.48 },
			{ 3.01, 7, 0, 1.89 }, { 3.01, 7, 3, 2.65 },
			{ 3.49, 3, 7, 3.32 }, { 3.49, 5, 5, 2.93 }, { 3.49, 7, 3, 2.73 },
			{ 4.24, 3, 4, 2.80 }, { 4.24, 3, 7, 3.27 }, { 4.24, 5, 2, 2.40 }, { 4.24, 5, 6, 2.58 },
			{ 4.24, 7, 0, 1.95 }, { 4.24, 7, 3, 2.29 },
			{ 5.04, 3, 2, 2.70 }, { 5.04, 3, 4, 2.66 }, { 5.04, 3, 7, 3.28 },
			{ 5.04, 5, 0, 2.09 }, { 5.04, 5, 2, 2.70 }, { 5.04, 5, 5, 2.93 },
			{ 5.04, 7, 0, 1.94 }, { 5.04, 7, 3, 2.26 },
			{ 4.00, 4, 10, 3.37 },
	};

	/**
	 * Landrum &amp; Babb, NASA TM-78813 (1979), Table I: cone-cylinder of l/d 6.67 (9.46 deg cone over
	 * 45 % of the length, f_N = 3, f_A = 3.67), Langley Unitary Plan tunnel, Re 6.6e6 per m, no
	 * transition strips; CN on the cylinder area at alpha = -4, -2, 2 and 4 deg.
	 * {M, CN(-4), CN(-2), CN(2), CN(4)} with the angles {-3.99/-4.00/-3.98/-4.01, -1.99/-2.01/
	 * -2.00/-2.00, 2.01/2.01/2.01/2.00, 4.03/3.99/4.00/4.01}.
	 */
	static final double[][] LANDRUM_CONE_CYLINDER = {
			{ 1.60, -0.1723, -0.0844, 0.0799, 0.1731 },
			{ 2.30, -0.2092, -0.1018, 0.0954, 0.2025 },
			{ 2.96, -0.2219, -0.1088, 0.0968, 0.2229 },
			{ 4.63, -0.2358, -0.1142, 0.1077, 0.2253 },
	};

	private static Rocket coneCylinder(double noseFineness, double afterbodyFineness) {
		double d = 0.0762;
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.CONICAL, noseFineness * d, d / 2);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		if (afterbodyFineness > 0) {
			BodyTube body = new BodyTube(afterbodyFineness * d, d / 2, 0.001);
			body.setFinish(ExternalComponent.Finish.POLISHED);
			stage.addChild(body);
		}
		rocket.enableEvents();
		return rocket;
	}

	/** {CN, CN per radian at alpha -> 0} at the given Mach and angle of attack. */
	private static double[] normalForce(Rocket rocket, double mach, double alphaDeg) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		FlightConditions conditions = new FlightConditions(config);
		conditions.setAtmosphericConditions(new AtmosphericConditions(288.15, 101325.0));
		conditions.setMach(mach);
		conditions.setAOA(Math.toRadians(alphaDeg));
		AerodynamicForces forces = new BarrowmanCalculator().getAerodynamicForces(config, conditions, new WarningSet());
		return new double[] { forces.getCN(), forces.getCP().getWeight() };
	}

	/**
	 * The model's zero-alpha CNa of finless cone-cylinders against the DATCOM Table 4.2.1.1-B
	 * test data: 4.9 % mean error over the 57 rows, and the rows with the Basic Finner's nose and a
	 * long afterbody (f_N 2.84, f_A 5-9, M 3-4) 1-7 % low. Extrapolating the charts linearly in
	 * f_A / f_N beyond 2, as DATCOM's sample problem does, would be worse on the rows beyond the
	 * charts (3.5 % mean error against 2.6 % with the charts held at f_A / f_N = 2).
	 */
	@Test
	void coneCylinderNormalForceSlopeMatchesDatcomTestData() {
		double sum = 0;
		double worstBasicFinnerNose = 0;
		StringBuilder rows = new StringBuilder();
		for (double[] r : DATCOM_CONE_CYLINDERS) {
			double cna = normalForce(coneCylinder(r[1], r[2]), r[0], 0)[1];
			ValidationLedger.point("datcom-cone-cylinder-cna", String.format("M %.2f fN %.2f fA %.2f", r[0], r[1], r[2]),
					cna, r[3]);
			double err = (cna - r[3]) / r[3];
			sum += Math.abs(err);
			if (r[1] == 2.84 && r[2] >= 5 && r[0] >= 3) {
				worstBasicFinnerNose = Math.max(worstBasicFinnerNose, Math.abs(err));
			}
			rows.append(String.format(" M%.2f fN%.2f fA%.2f %.2f/%.2f", r[0], r[1], r[2], cna, r[3]));
		}
		double mape = 100 * sum / DATCOM_CONE_CYLINDERS.length;
		TestLog.println("Cone-cylinder CNa (DATCOM 4.2.1.1-B) model/test:" + rows + String.format(" MAPE %.2f%%", mape));
		assertTrue(mape <= 5.5, String.format("cone-cylinder CNa MAPE %.2f%%:%s", mape, rows));
		assertTrue(worstBasicFinnerNose <= 0.075,"f_N 2.84 long-afterbody rows:" + rows);
	}

	/**
	 * Growth of the cone-cylinder normal force from 2 to 4 deg, CN(4) / (2 CN(2)) - 1 (antisymmetric
	 * means of the plus and minus angles), against Landrum &amp; Babb Table I: the data rise by
	 * 4-8 %, the model (Jorgensen's crossflow) by 5-6 %. This is the nonlinearity that makes the
	 * Basic Finner range CNa, reduced as a linear coefficient at 3 deg rms yaw, exceed the
	 * zero-alpha slope at M 3.7-4.3.
	 * <p>
	 * The level is checked only at M 4.63, where the model is within 2 %. At M 1.6-2.96 the model's
	 * slope is 10-27 % above Landrum's, but there Landrum's cone-cylinder also lies 10 % below
	 * DATCOM reference 28's similar body (f_N 2.84, f_A 3, M 1.72: 2.60 per rad), which the model
	 * matches; the two data sets disagree and the level is left to the DATCOM rows above.
	 */
	@Test
	void coneCylinderNormalForceGrowthMatchesLandrum() {
		Rocket rocket = coneCylinder(3.0, 11.0 / 3.0);
		StringBuilder rows = new StringBuilder();
		for (double[] r : LANDRUM_CONE_CYLINDER) {
			double cn2 = (r[3] - r[2]) / 2;
			double cn4 = (r[4] - r[1]) / 2;
			double dataGrowth = cn4 / (2 * cn2) - 1;
			double model2 = normalForce(rocket, r[0], 2)[0];
			double model4 = normalForce(rocket, r[0], 4)[0];
			double modelGrowth = model4 / (2 * model2) - 1;
			rows.append(String.format(" M%.2f CN2 %.4f/%.4f CN4 %.4f/%.4f growth %.3f/%.3f", r[0], model2, cn2,
					model4, cn4, modelGrowth, dataGrowth));
			assertEquals(dataGrowth, modelGrowth, 0.03, "growth at M " + r[0] + ":" + rows);
			if (r[0] > 4) {
				assertEquals(cn4, model4, 0.03 * cn4, "CN(4 deg) at M " + r[0]);
			}
		}
		TestLog.println("Landrum cone-cylinder CN model/data:" + rows);
	}
}
