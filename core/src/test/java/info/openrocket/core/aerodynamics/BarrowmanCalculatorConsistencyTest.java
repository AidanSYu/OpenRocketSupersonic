package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Map;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.Isolated;

import com.google.inject.Guice;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.aerodynamics.barrowman.SupersonicFinDamping;
import info.openrocket.core.logging.Warning;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.CoordinateIF;

/**
 * Consistency of {@link BarrowmanCalculator} results across its entry points:
 * CP via getCP, damping derivatives and moments, the forebody vortex side force,
 * and the model-sensitivity warning.
 */
@Isolated("mutates the global AblationConfig")
public class BarrowmanCalculatorConsistencyTest {

	@BeforeAll
	static void setup() {
		Application.setInjector(Guice.createInjector(new ServicesForTesting(), new PluginModule()));
	}

	@AfterEach
	void resetAblation() {
		AblationConfig.reset();
	}

	/**
	 * Cone-cylinder with the fins right behind the shoulder, where the shoulder
	 * expansion has not yet recovered, so the fin lift depends on the shock geometry.
	 */
	private static Rocket finsBehindShoulder() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.CONICAL, 0.15, 0.025));
		BodyTube body = new BodyTube(0.30, 0.025, 0.001);
		stage.addChild(body);
		TrapezoidFinSet fins = new TrapezoidFinSet(4, 0.05, 0.025, 0.02, 0.04);
		fins.setThickness(0.003);
		fins.setCrossSection(FinSet.CrossSection.SQUARE);
		fins.setAxialMethod(AxialMethod.TOP);
		fins.setAxialOffset(0.0);
		body.addChild(fins);
		rocket.enableEvents();
		return rocket;
	}

	private static FlightConditions conditions(FlightConfiguration config, double mach, double aoaDeg) {
		FlightConditions c = new FlightConditions(config);
		c.setMach(mach);
		c.setAOA(Math.toRadians(aoaDeg));
		return c;
	}

	@Test
	void cpFromGetCPMatchesFullEvaluationAfterADifferentMach() {
		Rocket rocket = finsBehindShoulder();
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();

		// A previous evaluation at another Mach used to leave its shock geometry
		// behind, and getCP reused it.
		calc.getAerodynamicForces(config, conditions(config, 0.5, 2), new WarningSet());
		CoordinateIF cpViaGetCP = calc.getCP(config, conditions(config, 2.0, 2), new WarningSet());

		BarrowmanCalculator fresh = new BarrowmanCalculator();
		CoordinateIF cpViaForces = fresh.getAerodynamicForces(config, conditions(config, 2.0, 2), new WarningSet()).getCP();

		assertEquals(cpViaForces.getX(), cpViaGetCP.getX(), 1e-9);
		assertEquals(cpViaForces.getWeight(), cpViaGetCP.getWeight(), 1e-9);

		// and the subsonic CP after a supersonic evaluation
		calc.getAerodynamicForces(config, conditions(config, 2.5, 2), new WarningSet());
		CoordinateIF cpSub = calc.getCP(config, conditions(config, 0.3, 2), new WarningSet());
		CoordinateIF cpSubFresh = new BarrowmanCalculator().getCP(config, conditions(config, 0.3, 2), new WarningSet());
		assertEquals(cpSubFresh.getX(), cpSub.getX(), 1e-9);
		assertEquals(cpSubFresh.getWeight(), cpSub.getWeight(), 1e-9);
	}

	/**
	 * Up to M 0.8 the applied pitch damping is the strip-theory sum over the per-component lift with
	 * Cm_alpha-dot = 0.4 Cmq. From M 1.1 it is the strip sum plus the supersonic linear-theory
	 * terms, recomputed here independently from the geometry: for the fins
	 * 2 CNa (c_r / d)^2 times the {@link SupersonicFinDamping} chord terms of the pitch centre's
	 * distance from the fin CP, for the body tubes the slender-body apparent mass
	 * -4 (S_c / S) integral S (x - x_m) dx / (A_ref d^2) in both Cmq and Cm_alpha-dot (integrated
	 * here from the component radii), with the cross-flow area S_c = A_ref CNa_nose / 2 of the nose
	 * lift, at most S.
	 */
	@Test
	void pitchDampingDerivativeMatchesStripTheorySum() {
		Rocket rocket = SupersonicTestRockets.makeConeCylinderFins();
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();
		double xcg = 0.45;
		for (double mach : new double[] { 0.5, 0.8, 0.95, 1.0, 1.05, 2.0, 3.0 }) {
			FlightConditions c = conditions(config, mach, 1);
			c.setPitchCenter(new Coordinate(xcg));
			AerodynamicForces total = calc.getAerodynamicForces(config, c, new WarningSet());

			// Hand sum over the per-component lift of the force analysis
			Map<RocketComponent, AerodynamicForces> analysis = new BarrowmanCalculator()
					.getForceAnalysis(config, c, new WarningSet());
			double d = c.getRefLength();
			double cmq = 0;
			double linear = 0;
			double forebodyCNa = 0;
			for (Map.Entry<RocketComponent, AerodynamicForces> e : analysis.entrySet()) {
				RocketComponent comp = e.getKey();
				if (!comp.isAerodynamic()) {
					continue;
				}
				CoordinateIF cp = e.getValue().getCP();
				if (cp.getWeight() > 0) {
					double arm = cp.getX() - xcg;
					cmq += -2.0 * cp.getWeight() * arm * arm / (d * d);
				}
				if (comp instanceof TrapezoidFinSet && cp.getWeight() > 0) {
					TrapezoidFinSet fins = (TrapezoidFinSet) comp;
					double root = fins.getRootChord();
					double span = fins.getHeight();
					double aspect = 2 * span * span / (span * (root + fins.getTipChord()) / 2);
					double tanLE = fins.getSweep() / span;
					double xLE = fins.toAbsolute(new Coordinate(0))[0].getX();
					double m = Math.max(mach, 1.1);
					double[] t = SupersonicFinDamping.chordTerms(Math.sqrt(m * m - 1), aspect, aspect * tanLE,
							fins.getTipChord() / root, (xcg - xLE) / root, (cp.getX() - xLE) / root);
					linear += 2 * cp.getWeight() * root * root / (d * d) * t[0];
				} else if (comp instanceof BodyTube) {
					info.openrocket.core.rocketcomponent.SymmetricComponent sym =
							(info.openrocket.core.rocketcomponent.SymmetricComponent) comp;
					double x0 = sym.toAbsolute(new Coordinate(0))[0].getX();
					int n = 2000;
					double h = sym.getLength() / n;
					double moment = 0;
					for (int i = 0; i < n; i++) {
						double x = (i + 0.5) * h;
						moment += Math.PI * Math.pow(sym.getRadius(x), 2) * (x0 + x - xcg) * h;
					}
					// cross-flow mass of the forebody lift, A_ref CNa / 2, at most the tube's own section
					double fraction = Math.min(1, forebodyCNa * c.getRefArea()
							/ (2 * Math.PI * Math.pow(((BodyTube) comp).getOuterRadius(), 2)));
					linear += -4 * fraction * moment / (c.getRefArea() * d * d);
				} else if (comp instanceof NoseCone) {
					forebodyCNa += cp.getWeight();
				}
			}
			if (mach <= 0.8) {
				assertEquals(cmq, total.getCmq(), 1e-9 * Math.abs(cmq), "Cmq at M=" + mach);
				assertEquals(1.4 * cmq, total.getPitchDampingDerivative(), 1e-9 * Math.abs(cmq));
			} else if (mach >= 1.1) {
				assertEquals(cmq + linear, total.getCmq(), 2e-3 * Math.abs(cmq), "Cmq at M=" + mach);
			} else {
				double lo = Math.min(cmq, cmq + linear);
				double hi = Math.max(cmq, cmq + linear);
				assertTrue(total.getCmq() >= lo - 1e-9 && total.getCmq() <= hi + 1e-9, "Cmq at M=" + mach);
			}
			assertTrue(total.getCmq() < 0, "Cmq must be damping (negative)");
		}
	}

	@Test
	void dampingMomentsOpposeRates() {
		Rocket rocket = SupersonicTestRockets.makeConeCylinderFins();
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();

		FlightConditions still = conditions(config, 0.6, 2);
		still.setPitchCenter(new Coordinate(0.45));
		AerodynamicForces base = calc.getAerodynamicForces(config, still, new WarningSet());

		FlightConditions pitching = still.clone();
		pitching.setPitchRate(2.0);
		AerodynamicForces p = calc.getAerodynamicForces(config, pitching, new WarningSet());
		// The stepper applies Cm about +Y, so a positive pitch rate must lower Cm
		assertTrue(p.getCm() < base.getCm(), "pitch damping must oppose a positive pitch rate");

		FlightConditions yawing = still.clone();
		yawing.setYawRate(2.0);
		AerodynamicForces y = calc.getAerodynamicForces(config, yawing, new WarningSet());
		// The stepper applies -Cyaw about +X, so a positive yaw rate must raise Cyaw
		assertTrue(y.getCyaw() > base.getCyaw(), "yaw damping must oppose a positive yaw rate");
		assertTrue(Math.abs(y.getYawDampingMoment()) > 0, "yaw damping must not be identically zero");

		double qHat = 2.0 * still.getRefLength() / (2.0 * still.getVelocity());
		assertEquals(-p.getPitchDampingDerivative() * qHat, p.getPitchDampingMoment(), 1e-12);
		assertEquals(p.getPitchDampingMoment(), y.getYawDampingMoment(), 1e-12,
				"axisymmetric rocket: yaw damping equals pitch damping");
	}

	@Test
	void vortexSideForceHasZeroMeanOverARollRevolution() {
		double cnForebody = 1.2;
		double xForebody = 0.1;
		double refLength = 0.05;
		int n = 360;
		double sum = 0;
		double maxAbs = 0;
		for (int i = 0; i < n; i++) {
			FlightConditions c = new FlightConditions(null);
			c.setRefLength(refLength);
			c.setMach(0.5);
			c.setAOA(Math.toRadians(45));
			c.setTheta(2 * Math.PI * i / n);
			AerodynamicForces f = new AerodynamicForces().zero();
			f.setForebodyNormalForce(cnForebody, xForebody);
			BarrowmanCalculator.applyAsymmetricVortexShedding(c, f);
			sum += f.getCside();
			maxAbs = Math.max(maxAbs, Math.abs(f.getCside()));
			// acts at the forebody load centre
			assertEquals(f.getCside() * xForebody / refLength, f.getCyaw(), 1e-12);
		}
		assertEquals(0.0, sum / n, 1e-12, "mean side force over a roll revolution");
		assertEquals(0.2 * cnForebody, maxAbs, 1e-3, "peak side force on the plateau");
	}

	@Test
	void vortexSideForceSuppressedBySpinAndNearBroadside() {
		AerodynamicForces f = new AerodynamicForces().zero();
		f.setForebodyNormalForce(1.0, 0.1);
		FlightConditions c = new FlightConditions(null);
		c.setRefLength(0.05);
		c.setMach(0.5);
		c.setAOA(Math.toRadians(45));
		c.setTheta(Math.PI / 2);

		FlightConditions spinning = c.clone();
		// p d / 2V = 0.05: well above the suppression threshold
		spinning.setRollRate(0.05 * 2 * c.getVelocity() / c.getRefLength());
		BarrowmanCalculator.applyAsymmetricVortexShedding(spinning, f);
		assertEquals(0.0, f.getCside(), 0, "spin suppresses the asymmetric vortices");

		FlightConditions broadside = c.clone();
		broadside.setAOA(Math.toRadians(85));
		BarrowmanCalculator.applyAsymmetricVortexShedding(broadside, f);
		assertEquals(0.0, f.getCside(), 0, "no steady asymmetric side force near 90 deg");

		BarrowmanCalculator.applyAsymmetricVortexShedding(c, f);
		assertEquals(0.2, f.getCside(), 1e-12);
	}

	@Test
	void nonDefaultAblationKnobRaisesWarning() {
		Rocket rocket = SupersonicTestRockets.makeConeCylinderFins();
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();

		WarningSet clean = new WarningSet();
		calc.getAerodynamicForces(config, conditions(config, 0.5, 2), clean);
		assertFalse(clean.contains(Warning.ABLATION_ACTIVE));

		AblationConfig.setAtmosphericDensityScale(1.05);
		WarningSet forces = new WarningSet();
		calc.getAerodynamicForces(config, conditions(config, 0.5, 2), forces);
		assertTrue(forces.contains(Warning.ABLATION_ACTIVE));
		WarningSet analysis = new WarningSet();
		calc.getForceAnalysis(config, conditions(config, 0.5, 2), analysis);
		assertTrue(analysis.contains(Warning.ABLATION_ACTIVE));

		AblationConfig.reset();
		assertFalse(AblationConfig.anyActive());
	}
}
