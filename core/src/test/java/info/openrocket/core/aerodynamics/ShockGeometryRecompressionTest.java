package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.aerodynamics.shocks.ObliqueShockSolver;
import info.openrocket.core.aerodynamics.shocks.PrandtlMeyerExpansion;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.startup.Application;

/**
 * Pressure recovery downstream of a nose shoulder in {@link ShockGeometry}.
 * <p>
 * The flow over a cone-cylinder expands around the shoulder and then recompresses
 * toward freestream static pressure within a few body diameters (Syvertson &amp;
 * Dennis, NACA TR 1328). The former marching held the shoulder Prandtl-Meyer state
 * constant down the whole body tube, so fins saw a Mach number up to 0.2-0.35 above
 * freestream (3:1 cone-cylinder at M 2: 2.19).
 */
public class ShockGeometryRecompressionTest {

	private static final double CONE_LENGTH = 0.15;
	private static final double RADIUS = 0.025;
	private static final double DIAMETER = 2 * RADIUS;

	@BeforeAll
	static void setup() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		Injector injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	private static ShockGeometry compute(Rocket rocket, double mach) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(mach);
		return ShockGeometry.compute(config, conditions);
	}

	@Test
	void coneCylinderShoulderIsPrandtlMeyerThenRecovers() {
		Rocket rocket = SupersonicTestRockets.makeConeCylinder();
		double mach = 2.0;
		ShockGeometry sg = compute(rocket, mach);

		// Right at the shoulder: first-order shock-expansion (cone surface + PM corner)
		double cone = Math.atan2(RADIUS, CONE_LENGTH);
		ObliqueShockSolver.ObliqueShockResult surface = ObliqueShockSolver.solveCone(mach, cone, 1.4);
		double pmMach = PrandtlMeyerExpansion.downstreamMach(surface.m2, cone, 1.4);
		ShockGeometry.LocalConditions shoulder = sg.getConditionsAt(CONE_LENGTH + 1e-9);
		assertEquals(pmMach, shoulder.localMach, 1e-6);
		assertTrue(shoulder.localMach > 2.15, "shoulder over-expansion expected, got " + shoulder.localMach);

		// Three calibers aft the flow has recompressed to within 2 % of freestream
		// (the former code still read 2.19 here)
		ShockGeometry.LocalConditions aft = sg.getConditionsAt(CONE_LENGTH + 3 * DIAMETER);
		assertEquals(mach, aft.localMach, 0.02 * mach, "local Mach 3 calibers aft of the shoulder");
		assertEquals(1.0, aft.pressureRatio, 0.05);

		// Far aft the flow is back at freestream to within the (tiny) nose-shock total-pressure
		// loss and the last of the exponential recovery (TR 1328 eq. (4) recovery length is
		// about 1.6 calibers here, so a residual over-expansion of ~1e-4 in Mach remains)
		ShockGeometry.LocalConditions end = sg.getConditionsAt(CONE_LENGTH + 0.6 - 1e-9);
		assertEquals(mach, end.localMach, 0.01, "fully recovered Mach should sit at freestream");
		assertEquals(1.0, end.pressureRatio, 1e-3);
	}

	@Test
	void recoveryIsMonotonicDownTheBody() {
		ShockGeometry sg = compute(SupersonicTestRockets.makeConeCylinder(), 2.5);
		double prev = Double.POSITIVE_INFINITY;
		for (double x = CONE_LENGTH; x <= CONE_LENGTH + 0.6; x += 0.005) {
			double m = sg.getConditionsAt(x).localMach;
			assertTrue(m <= prev + 1e-12, "local Mach should decrease monotonically during recovery at x=" + x);
			prev = m;
		}
	}

	@Test
	void finStationNearFreestreamJustAboveSonic() {
		// At M 1.05 the 9.5 deg cone shock is detached. The former code reset the
		// flow to freestream at the body tube and then expanded it AGAIN by the tip
		// angle, so the aft body read M ~ 1.3-1.4.
		Rocket rocket = SupersonicTestRockets.makeConeCylinder();
		for (double mach : new double[] { 1.02, 1.05, 1.08, 1.12 }) {
			ShockGeometry sg = compute(rocket, mach);
			double m = sg.getConditionsAt(CONE_LENGTH + 0.5).localMach;
			assertEquals(mach, m, 0.02 * mach, "aft-body Mach at M=" + mach);
		}
	}

	@Test
	void aftBodyMachContinuousThroughShockAttachment() {
		// The nose shock of the 3:1 cone attaches just above M 1; the aft-body local
		// Mach must not jump there or anywhere else in the low supersonic range.
		Rocket rocket = SupersonicTestRockets.makeConeCylinder();
		double x = CONE_LENGTH + 0.45;
		double prev = compute(rocket, 1.001).getConditionsAt(x).localMach;
		for (double mach = 1.002; mach <= 1.6; mach += 0.001) {
			double m = compute(rocket, mach).getConditionsAt(x).localMach;
			assertTrue(Math.abs(m - prev) < 0.01,
					String.format("aft-body Mach jumps at M=%.3f: %.4f -> %.4f", mach, prev, m));
			prev = m;
		}
	}

	@Test
	void detachedFlareCompressionIsNotDropped() {
		// 5 deg flare at local M ~ 1.2 exceeds theta_max (~3.9 deg): the shock detaches.
		// The compression used to be dropped (with a warning per sub-step); it now falls
		// back to a normal shock, so the pressure on the flare rises.
		double flareAngle = Math.toRadians(5.0);
		double flareLength = 0.05;
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.CONICAL, 0.15, RADIUS));
		stage.addChild(new BodyTube(0.4, RADIUS, 0.001));
		Transition flare = new Transition();
		flare.setShapeType(Transition.Shape.CONICAL);
		flare.setForeRadius(RADIUS);
		flare.setAftRadius(RADIUS + flareLength * Math.tan(flareAngle));
		flare.setLength(flareLength);
		stage.addChild(flare);
		rocket.enableEvents();

		double mach = 1.2;
		ShockGeometry sg = compute(rocket, mach);
		double beforeFlare = sg.getConditionsAt(0.15 + 0.4 - 1e-6).pressureRatio;
		double onFlare = sg.getConditionsAt(0.15 + 0.4 + 0.5 * flareLength).pressureRatio;
		assertTrue(onFlare > 1.2 * beforeFlare,
				"flare compression missing: p before=" + beforeFlare + " on flare=" + onFlare);
	}

	@Test
	void cachedGeometryMatchesExactAndIsContinuous() {
		Rocket rocket = SupersonicTestRockets.makeConeCylinderFins();
		FlightConfiguration config = rocket.getSelectedConfiguration();
		ShockGeometry.Cache cache = new ShockGeometry.Cache();
		FlightConditions conditions = new FlightConditions(config);
		double prev = Double.NaN;
		for (double mach = 1.05; mach < 3.0; mach += 0.00037) {
			conditions.setMach(mach);
			ShockGeometry exact = ShockGeometry.compute(config, conditions);
			ShockGeometry cached = cache.get(config, conditions);
			assertEquals(exact.getStationCount(), cached.getStationCount());
			for (int i = 0; i < exact.getStationCount(); i++) {
				ShockGeometry.LocalConditions e = exact.getStations().get(i);
				ShockGeometry.LocalConditions c = cached.getStations().get(i);
				assertEquals(e.x, c.x, 0);
				assertEquals(e.localMach, c.localMach, 2e-4, "localMach at M=" + mach + " x=" + e.x);
				assertEquals(e.pressureRatio, c.pressureRatio, 2e-4, "pressureRatio at M=" + mach + " x=" + e.x);
				assertEquals(e.dynamicPressureRatio, c.dynamicPressureRatio, 2e-4, "q ratio at M=" + mach);
			}
			double m = cached.getConditionsAt(0.7).localMach;
			if (!Double.isNaN(prev)) {
				assertTrue(Math.abs(m - prev) < 1e-3, "cached local Mach jumps at M=" + mach);
			}
			prev = m;
		}
	}
}
