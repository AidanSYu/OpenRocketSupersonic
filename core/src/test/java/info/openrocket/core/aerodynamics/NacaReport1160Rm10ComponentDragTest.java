package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import com.google.inject.Guice;
import com.google.inject.Injector;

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
 * Supersonic drag components of the NACA RM-10 with and without its fins, against the Lewis
 * 8- by 6-foot tunnel results compiled by A.J. Evans, "The Zero-Lift Drag of a Slender Body of
 * Revolution (NACA RM-10 Research Model) as Determined from Tests in Several Wind Tunnels and in
 * Flight at Supersonic Speeds", NACA Report 1160 (1954): Fig. 6 (body alone: total, base,
 * forebody pressure and friction drag) and Fig. 8 (body with four fins: total and base drag), both
 * at R about 30e6 on the 73.25 in body, natural transition, M 1.49-1.98, on the body frontal area.
 * <p>
 * Geometry (NACA TN 3320 Fig. 1, half scale): parabolic-arc body Y = 3.000 - 0.0014814 X^2 in,
 * maximum at station 45, cut off at station 73.25 (base radius 1.818 in); four untapered fins swept
 * 60 deg, 4.535 in chord normal to the leading edge (9.07 in streamwise), circular-arc section
 * 10 % thick normal to the leading edge, root leading edge at station 64.5, tips at 8.97 in radius.
 * <p>
 * The fins' share of the drag is isolated the way the data allow: the foredrag (total minus base)
 * with fins minus that without, which carries the fins' friction and wave drag and any fin-body
 * interference. ORP's sharp-biconvex fin model reproduces it within about 5 %; nothing in these
 * data calls for an additional supersonic fin-body interference drag (such as the Barrowman
 * interference term that RASAero II reports, about equal to the fin friction).
 * <p>
 * The body's forebody pressure drag, 0.042-0.045 in the tunnel, is the nose's wave drag plus that
 * of the parabolic afterbody; ORP charged the latter nothing (a boattail of fineness ratio 3 or
 * more had no pressure drag) until the afterbody wave drag of linearized theory
 * ({@code barrowman.AfterbodyWaveDrag}) was added, and now matches within 8 %.
 */
public class NacaReport1160Rm10ComponentDragTest {
	static final double IN = 0.0254;
	static final double SCALE = 0.5;
	static final double BODY_LENGTH = 146.5 * IN * SCALE;

	@BeforeAll
	static void setup() {
		Injector injector = Guice.createInjector(new ServicesForTesting(), new PluginModule());
		Application.setInjector(injector);
	}

	static Rocket rm10(boolean withFins) {
		Rocket rocket = new Rocket();
		rocket.setPerfectFinish(true);
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		// Y = Ymax (2 x/L - (x/L)^2) ahead of the maximum: OpenRocket's PARABOLIC shape, K = 1
		NoseCone nose = new NoseCone(Transition.Shape.PARABOLIC, 90 * IN * SCALE, 6.0 * IN * SCALE);
		nose.setShapeParameter(1.0);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		// The same parabola aft of the maximum, tangent at its fore end
		Transition aft = new Transition();
		aft.setShapeType(Transition.Shape.PARABOLIC);
		aft.setShapeParameter(1.0);
		aft.setForeRadius(6.0 * IN * SCALE);
		aft.setAftRadius(3.636 * IN * SCALE);
		aft.setLength(56.5 * IN * SCALE);
		aft.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(aft);
		if (withFins) {
			double chord = 9.07 / Math.cos(Math.toRadians(60)) * IN * SCALE;
			double span = (17.94 - 4.873) * IN * SCALE;
			TrapezoidFinSet fins = new TrapezoidFinSet(4, chord, chord, span * Math.tan(Math.toRadians(60)), span);
			fins.setThickness(0.907 * IN * SCALE);
			fins.setCrossSection(FinSet.CrossSection.AIRFOIL);
			fins.setLeadingEdgeRadius(0); // sharp circular arc
			fins.setFinish(ExternalComponent.Finish.POLISHED);
			FreeformFinSet onAfterbody = FreeformFinSet.convertFinSet(fins);
			onAfterbody.setAxialMethod(AxialMethod.TOP);
			onAfterbody.setAxialOffset((129 - 90) * IN * SCALE);
			aft.addChild(onAfterbody);
		}
		rocket.enableEvents();
		return rocket;
	}

	/** {total, base, pressure (foredrag), friction} at the tunnel Reynolds number. */
	static double[] components(boolean withFins, double mach) {
		Rocket rocket = rm10(withFins);
		var config = rocket.getSelectedConfiguration();
		// Static temperature for a 300 K stagnation temperature; pressure set for R = 30e6
		double t = 300.0 / (1 + 0.2 * mach * mach);
		AtmosphericConditions probe = new AtmosphericConditions(t, 101325);
		double re0 = mach * probe.getMachSpeed() * BODY_LENGTH / probe.getKinematicViscosity();
		FlightConditions fc = new FlightConditions(config);
		fc.setAtmosphericConditions(new AtmosphericConditions(t, 101325 * 30e6 / re0));
		fc.setMach(mach);
		fc.setAOA(0);
		AerodynamicForces f = new BarrowmanCalculator().getAerodynamicForces(config, fc, new WarningSet());
		return new double[] { f.getCD(), f.getBaseCD(), f.getPressureCD(), f.getFrictionCD() };
	}

	@ParameterizedTest(name = "Report 1160 M={0}")
	@CsvSource({
			// M, body alone: CDT, CDB, CDp, CDf (Fig. 6); with fins: CDT, CDB (Fig. 8)
			"1.49, 0.155, 0.034, 0.045, 0.078, 0.255, 0.041",
			"1.59, 0.153, 0.034, 0.045, 0.077, 0.254, 0.039",
			"1.78, 0.150, 0.034, 0.043, 0.075, 0.253, 0.037",
			"1.98, 0.148, 0.034, 0.042, 0.073, 0.251, 0.036",
	})
	void finAndBodyComponents(double mach, double bodyTotal, double bodyBase, double bodyPressure,
			double bodyFriction, double finnedTotal, double finnedBase) {
		double[] body = components(false, mach);
		double[] finned = components(true, mach);
		double finIncrement = (finnedTotal - finnedBase) - (bodyTotal - bodyBase);
		double orpFinIncrement = (finned[0] - finned[1]) - (body[0] - body[1]);
		TestLog.printf("RM-10 M=%.2f  fins: data %.4f ORP %.4f | body friction %.4f/%.4f pressure %.4f/%.4f "
				+ "base %.4f/%.4f | finned total %.4f/%.4f%n", mach, finIncrement, orpFinIncrement, bodyFriction,
				body[3], bodyPressure, body[2], bodyBase, body[1], finnedTotal, finned[0]);
		ValidationLedger.point("rm10-report1160-fin-increment", "M " + mach, orpFinIncrement, finIncrement);
		ValidationLedger.point("rm10-report1160-body-friction", "M " + mach, body[3], bodyFriction);
		ValidationLedger.point("rm10-report1160-body-base", "M " + mach, body[1], bodyBase);
		ValidationLedger.point("rm10-report1160-body-pressure", "M " + mach, body[2], bodyPressure);
		assertEquals(finIncrement, orpFinIncrement, 0.12 * finIncrement, "fin foredrag increment");
		assertEquals(bodyFriction, body[3], 0.12 * bodyFriction, "body friction");
		assertEquals(bodyBase, body[1], 0.20 * bodyBase, "body base drag");
		assertEquals(bodyPressure, body[2], 0.12 * bodyPressure, "body forebody pressure drag");
	}
}
