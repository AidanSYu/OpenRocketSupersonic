package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.aerodynamics.barrowman.SymmetricComponentCalc;
import info.openrocket.core.aerodynamics.shocks.NormalShockRelations;
import info.openrocket.core.aerodynamics.shocks.ObliqueShockSolver;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.startup.Application;

/**
 * Continuity of the ShockGeometry surface flow where its inputs are discontinuous: the jumps of
 * the surface Mach number at the nose tip, at shocks and at corners, as the fin planform average
 * integrates across them, and the detachment of the nose shock.
 */
public class ShockGeometryContinuityTest {

	private static final double GAMMA = 1.4;

	@BeforeAll
	static void setup() {
		Application.setInjector(Guice.createInjector(new ServicesForTesting(), new PluginModule()));
	}

	/** Conical nose, tube, conical flare and a larger tube: jumps at the tip and at both flare corners. */
	private static FlightConfiguration noseTubeFlare(double noseLength) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.CONICAL, noseLength, 0.025));
		stage.addChild(new BodyTube(0.2, 0.025, 0.001));
		Transition flare = new Transition();
		flare.setShapeType(Transition.Shape.CONICAL);
		flare.setForeRadiusAutomatic(false);
		flare.setAftRadiusAutomatic(false);
		flare.setForeRadius(0.025);
		flare.setAftRadius(0.035);
		flare.setLength(0.04);
		stage.addChild(flare);
		stage.addChild(new BodyTube(0.2, 0.035, 0.001));
		rocket.enableEvents();
		return rocket.getSelectedConfiguration();
	}

	private static ShockGeometry geometry(FlightConfiguration config, double mach) {
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(mach);
		return ShockGeometry.compute(config, conditions);
	}

	/** The integrand of the perturbation integral: surface minus reference Mach, 0 ahead of the body. */
	private static double perturbation(ShockGeometry g, double x, double ref) {
		double m = g.getSurfaceMachAt(x);
		return Double.isNaN(m) ? 0 : m - ref;
	}

	/**
	 * The integral equals a fine midpoint quadrature of the piecewise-linear surface Mach number
	 * (zero ahead of the tip), and it is Lipschitz in its end points with constant twice the
	 * largest |perturbation|: sliding a window across the tip and the flare corners never steps.
	 * A sum of point samples, which the fin planform average was, steps by the size of the jump
	 * each time a sample crosses it.
	 */
	@Test
	void perturbationIntegralIsExactAndContinuousAcrossJumps() {
		FlightConfiguration config = noseTubeFlare(0.1);
		for (double mach : new double[] { 1.2, 2.0, 4.0 }) {
			ShockGeometry g = geometry(config, mach);
			double a = -0.03;
			double b = 0.52;
			int n = 400_000;
			double h = (b - a) / n;
			double quadrature = 0;
			double largest = 0;
			for (int i = 0; i < n; i++) {
				double p = perturbation(g, a + (i + 0.5) * h, mach);
				quadrature += p * h;
				largest = Math.max(largest, Math.abs(p));
			}
			double exact = g.surfaceMachPerturbationIntegral(a, b, mach);
			assertEquals(quadrature, exact, 1e-5 * largest * (b - a), "M " + mach);

			double width = 0.06;
			double step = 1e-5;
			double previous = g.surfaceMachPerturbationIntegral(a, a + width, mach);
			for (double x = a + step; x <= 0.4; x += step) {
				double value = g.surfaceMachPerturbationIntegral(x, x + width, mach);
				assertTrue(Math.abs(value - previous) <= 2 * largest * step * (1 + 1e-9) + 1e-15,
						"M " + mach + " window at " + x + ": step " + (value - previous));
				previous = value;
			}
		}
	}

	/**
	 * The surface state behind a detached nose shock ({@link SymmetricComponentCalc#detachedConeSurface})
	 * ends at both exact limits. On a 90 deg face it is the stagnation point behind the normal
	 * shock: the Rayleigh pitot pressure and the normal-shock total-pressure ratio of NACA Report
	 * 1135, Table I (M 1.5: p0/p0_inf 0.9298, pitot p0'/p 3.413; M 2: 0.7209, 5.640; M 3: 0.3283,
	 * 12.06), with zero surface Mach number. Just past detachment it is the attached
	 * Taylor-Maccoll cone at the detachment angle (within 1 % in pressure and 0.5 % in total
	 * pressure), and between them the pressure rises and the total pressure falls monotonically.
	 */
	@Test
	void detachedNoseSurfaceSpansConeDetachmentToStagnation() {
		double[][] table1 = { { 1.5, 0.9298, 3.413 }, { 2.0, 0.7209, 5.640 }, { 3.0, 0.3283, 12.06 } };
		for (double[] row : table1) {
			double mach = row[0];
			double[] face = SymmetricComponentCalc.detachedConeSurface(mach, Math.PI / 2);
			assertEquals(row[1], face[1], 5e-4, "p0 ratio at M " + mach);
			assertEquals(row[2], face[0], 2e-3 * row[2], "pitot pressure at M " + mach);
			assertEquals(NormalShockRelations.totalPressureRatio(mach, GAMMA), face[1], 1e-12);

			double thetaDet = coneDetachmentAngle(mach);
			ObliqueShockSolver.ObliqueShockResult cone = ObliqueShockSolver.solveCone(mach, thetaDet - 1e-4, GAMMA);
			double[] detached = SymmetricComponentCalc.detachedConeSurface(mach, thetaDet + 1e-4);
			assertEquals(cone.pressureRatio, detached[0], 0.01 * cone.pressureRatio, "pressure at detachment, M " + mach);
			assertEquals(cone.totalPressureRatio, detached[1], 0.005, "total pressure at detachment, M " + mach);

			double[] previous = detached;
			for (double theta = thetaDet + 0.01; theta <= Math.PI / 2; theta += 0.01) {
				double[] s = SymmetricComponentCalc.detachedConeSurface(mach, theta);
				assertTrue(s[0] >= previous[0] - 1e-12 && s[1] <= previous[1] + 1e-12,
						"monotone at M " + mach + ", " + Math.toDegrees(theta) + " deg");
				previous = s;
			}
		}
	}

	/** Largest attached cone half-angle at this Mach number, by bisection on the cone solver. */
	private static double coneDetachmentAngle(double mach) {
		double lo = 0.01;
		double hi = Math.toRadians(60);
		for (int i = 0; i < 40; i++) {
			double mid = 0.5 * (lo + hi);
			boolean attached;
			try {
				ObliqueShockSolver.solveCone(mach, mid, GAMMA);
				attached = true;
			} catch (IllegalArgumentException e) {
				attached = false;
			}
			if (attached) {
				lo = mid;
			} else {
				hi = mid;
			}
		}
		return lo;
	}

	/**
	 * A 38.7 deg cone (the equivalent cone of a short blunt nose) detaches its shock near M 1.6.
	 * The Mach number of the recovered stream on the tube behind it moves smoothly through
	 * detachment: under 0.3 % per 0.002 of Mach over M 1.4-2.0. With the surface stream put
	 * through the full normal shock past detachment it stepped by 2-3 % there (fuzz round 6, seeds
	 * 13029003 and 19030287).
	 */
	@Test
	void recoveredStreamIsContinuousThroughNoseShockDetachment() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.CONICAL, 0.03125, 0.025));
		stage.addChild(new BodyTube(0.5, 0.025, 0.001));
		rocket.enableEvents();
		FlightConfiguration config = rocket.getSelectedConfiguration();
		double station = 0.03125 + 0.3;
		double previous = geometry(config, 1.4).getConditionsAt(station).localMach;
		double worst = 0;
		for (int i = 1; i <= 300; i++) {
			double mach = 1.4 + 0.002 * i;
			double m = geometry(config, mach).getConditionsAt(station).localMach;
			worst = Math.max(worst, Math.abs(m - previous) / m);
			previous = m;
		}
		assertTrue(worst < 0.003, "largest relative step of the tube Mach number " + worst);
	}
}
