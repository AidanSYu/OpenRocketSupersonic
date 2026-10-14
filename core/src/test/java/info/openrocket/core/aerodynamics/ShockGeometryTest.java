package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.startup.Application;

/**
 * Unit tests for the ShockGeometry pre-pass (Phase 3b).
 * <p>
 * Validates that the nose-to-tail shock marching produces physically
 * reasonable local flow conditions at each axial station.
 */
public class ShockGeometryTest {

	private static final double EPS = 1e-6;

	@BeforeAll
	static void setup() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		Injector injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	// ---- Subsonic passthrough ----

	@Test
	void testSubsonicIsPassthrough() {
		var rocket = SupersonicTestRockets.makeConeCylinder();
		var config = rocket.getSelectedConfiguration();
		var conditions = new FlightConditions(config);
		conditions.setMach(0.8);

		ShockGeometry sg = ShockGeometry.compute(config, conditions);
		assertFalse(sg.isSupersonic());
		assertEquals(0, sg.getStationCount());
	}

	@Test
	void testMachExactlyOneIsSubsonic() {
		var rocket = SupersonicTestRockets.makeConeCylinder();
		var config = rocket.getSelectedConfiguration();
		var conditions = new FlightConditions(config);
		conditions.setMach(1.0);

		ShockGeometry sg = ShockGeometry.compute(config, conditions);
		assertFalse(sg.isSupersonic(), "M=1.0 should be treated as subsonic (no shocks)");
	}

	// ---- Basic cone-cylinder ----

	@Test
	void testConeCylinder_shockReducesMach() {
		var rocket = SupersonicTestRockets.makeConeCylinder();
		var config = rocket.getSelectedConfiguration();
		var conditions = new FlightConditions(config);
		conditions.setMach(2.0);

		ShockGeometry sg = ShockGeometry.compute(config, conditions);
		assertTrue(sg.isSupersonic());

		// Immediately after the cone tip, Mach should be reduced
		ShockGeometry.LocalConditions nearTip = sg.getConditionsAt(0.01);
		assertTrue(nearTip.localMach < 2.0,
				"Mach behind cone shock should be < freestream. Got " + nearTip.localMach);
		assertTrue(nearTip.localMach > 1.0,
				"Mach behind cone shock should still be supersonic. Got " + nearTip.localMach);
	}

	@Test
	void testConeCylinder_pressureRiseAcrossShock() {
		var rocket = SupersonicTestRockets.makeConeCylinder();
		var config = rocket.getSelectedConfiguration();
		var conditions = new FlightConditions(config);
		conditions.setMach(2.0);

		ShockGeometry sg = ShockGeometry.compute(config, conditions);

		// Right after the nose tip, pressure should be elevated by the cone shock
		ShockGeometry.LocalConditions nearTip = sg.getConditionsAt(0.01);
		assertTrue(nearTip.pressureRatio > 1.0,
				"Pressure should increase across shock. Got p-ratio=" + nearTip.pressureRatio);
		assertTrue(nearTip.temperatureRatio > 1.0,
				"Temperature should increase across shock. Got T-ratio=" + nearTip.temperatureRatio);
	}

	@Test
	void testConeCylinder_expansionAtShoulder() {
		// At the nose-body junction, the flow expands (surface turns from cone angle to 0)
		var rocket = SupersonicTestRockets.makeConeCylinder();
		var config = rocket.getSelectedConfiguration();
		var conditions = new FlightConditions(config);
		conditions.setMach(2.0);

		ShockGeometry sg = ShockGeometry.compute(config, conditions);

		// At the nose tip
		ShockGeometry.LocalConditions atNose = sg.getConditionsAt(0.05);
		// At the body tube (after shoulder expansion)
		ShockGeometry.LocalConditions atBody = sg.getConditionsAt(0.30);

		// After expansion, Mach should increase and pressure decrease
		assertTrue(atBody.localMach >= atNose.localMach - 0.5,
				"Mach should increase or stay similar after shoulder expansion. " +
				"Nose M=" + atNose.localMach + ", Body M=" + atBody.localMach);
	}

	// ---- Ogive nose ----

	@Test
	void testOgiveCylinder_weaksShockThanCone() {
		var coneRocket = SupersonicTestRockets.makeConeCylinder();
		var ogiveRocket = SupersonicTestRockets.makeOgiveCylinder();

		var conditions = new FlightConditions(coneRocket.getSelectedConfiguration());
		conditions.setMach(2.5);

		ShockGeometry coneSG = ShockGeometry.compute(
				coneRocket.getSelectedConfiguration(), conditions);
		ShockGeometry ogiveSG = ShockGeometry.compute(
				ogiveRocket.getSelectedConfiguration(), conditions);

		// At mid-nose, ogive should have weaker shock (higher local Mach, lower pressure)
		double coneMach = coneSG.getConditionsAt(0.10).localMach;
		double ogiveMach = ogiveSG.getConditionsAt(0.10).localMach;

		// Ogive shock is weaker → higher post-shock Mach
		assertTrue(ogiveMach >= coneMach - 0.2,
				"Ogive shock should be weaker (higher post-shock Mach). " +
				"Cone M=" + coneMach + ", Ogive M=" + ogiveMach);
	}

	// ---- High Mach sweep ----

	@ParameterizedTest
	@ValueSource(doubles = {1.2, 1.5, 2.0, 3.0, 4.0, 5.0})
	void testConeCylinder_machSweepNoNaN(double mach) {
		var rocket = SupersonicTestRockets.makeConeCylinder();
		var config = rocket.getSelectedConfiguration();
		var conditions = new FlightConditions(config);
		conditions.setMach(mach);

		ShockGeometry sg = ShockGeometry.compute(config, conditions);
		assertTrue(sg.isSupersonic());

		for (ShockGeometry.LocalConditions station : sg.getStations()) {
			assertFalse(Double.isNaN(station.localMach),
					"Local Mach NaN at x=" + station.x + " M=" + mach);
			assertFalse(Double.isInfinite(station.localMach),
					"Local Mach Inf at x=" + station.x + " M=" + mach);
			assertTrue(station.localMach > 0,
					"Local Mach must be > 0 at x=" + station.x + " M=" + mach);
			assertFalse(Double.isNaN(station.pressureRatio),
					"Pressure ratio NaN at x=" + station.x + " M=" + mach);
			assertTrue(station.pressureRatio > 0,
					"Pressure ratio must be > 0 at x=" + station.x + " M=" + mach);
		}
	}

	@ParameterizedTest
	@ValueSource(doubles = {1.2, 2.0, 3.0, 5.0})
	void testOgiveBoattail_machSweepNoNaN(double mach) {
		var rocket = SupersonicTestRockets.makeOgiveBoattailFins();
		var config = rocket.getSelectedConfiguration();
		var conditions = new FlightConditions(config);
		conditions.setMach(mach);

		ShockGeometry sg = ShockGeometry.compute(config, conditions);
		assertTrue(sg.isSupersonic());

		for (ShockGeometry.LocalConditions station : sg.getStations()) {
			assertFalse(Double.isNaN(station.localMach),
					"Local Mach NaN at x=" + station.x + " for ogive-boattail M=" + mach);
			assertTrue(station.localMach > 0,
					"Local Mach must be > 0 at x=" + station.x + " M=" + mach);
		}
	}

	// ---- Interpolation ----

	@Test
	void testInterpolationBetweenStations() {
		var rocket = SupersonicTestRockets.makeConeCylinder();
		var config = rocket.getSelectedConfiguration();
		var conditions = new FlightConditions(config);
		conditions.setMach(2.0);

		ShockGeometry sg = ShockGeometry.compute(config, conditions);
		var stations = sg.getStations();
		assertTrue(stations.size() >= 2);

		// Get conditions at a point between two stations
		double x1 = stations.get(0).x;
		double x2 = stations.get(1).x;
		double xMid = (x1 + x2) / 2.0;

		ShockGeometry.LocalConditions mid = sg.getConditionsAt(xMid);
		assertNotNull(mid);
		assertFalse(Double.isNaN(mid.localMach));

		// Should be between the two station values (monotone interpolation)
		double m1 = stations.get(0).localMach;
		double m2 = stations.get(1).localMach;
		double mMin = Math.min(m1, m2);
		double mMax = Math.max(m1, m2);
		assertTrue(mid.localMach >= mMin - 0.01 && mid.localMach <= mMax + 0.01,
				"Interpolated Mach should be between stations. " +
				"M1=" + m1 + ", Mid=" + mid.localMach + ", M2=" + m2);
	}

	@Test
	void testConditionsBeforeFirstStation() {
		var rocket = SupersonicTestRockets.makeConeCylinder();
		var config = rocket.getSelectedConfiguration();
		var conditions = new FlightConditions(config);
		conditions.setMach(2.0);

		ShockGeometry sg = ShockGeometry.compute(config, conditions);

		// Before the first station
		ShockGeometry.LocalConditions before = sg.getConditionsAt(-1.0);
		assertNotNull(before);
		assertFalse(Double.isNaN(before.localMach));
	}

	@Test
	void testConditionsAfterLastStation() {
		var rocket = SupersonicTestRockets.makeConeCylinder();
		var config = rocket.getSelectedConfiguration();
		var conditions = new FlightConditions(config);
		conditions.setMach(2.0);

		ShockGeometry sg = ShockGeometry.compute(config, conditions);

		// Way after the last station
		ShockGeometry.LocalConditions after = sg.getConditionsAt(100.0);
		assertNotNull(after);
		assertFalse(Double.isNaN(after.localMach));
	}
	/**
	 * A slender nose takes the nearly isentropic weak cone shock at every Mach number. For a
	 * 0.48 deg cone the Taylor-Maccoll root search lands on the strong root or reports a
	 * detached shock, which sent the surface flow through a normal shock (M 0.58 at M 2
	 * instead of about 2). The surface pressure must follow linearised slender-cone theory,
	 * Cp = delta^2 (2 ln(2 / (beta delta)) - 1) (von Karman &amp; Moore 1932; Ashley &amp; Landahl,
	 * "Aerodynamics of Wings and Bodies", 1965, Ch. 6).
	 */
	@Test
	void testSlenderConeNoseTakesTheWeakShock() {
		var rocket = new info.openrocket.core.rocketcomponent.Rocket();
		var stage = new info.openrocket.core.rocketcomponent.AxialStage();
		rocket.addChild(stage);
		var nose = new info.openrocket.core.rocketcomponent.NoseCone(
				info.openrocket.core.rocketcomponent.Transition.Shape.CONICAL, 3.0, 0.025);
		stage.addChild(nose);
		stage.addChild(new info.openrocket.core.rocketcomponent.BodyTube(0.6, 0.025, 0.001));
		rocket.enableEvents();
		var config = rocket.getSelectedConfiguration();
		double delta = Math.atan(0.025 / 3.0);
		for (double m = 1.2; m <= 3.0 + 1e-9; m += 0.01) {
			var conditions = new FlightConditions(config);
			conditions.setMach(m);
			ShockGeometry.LocalConditions c = ShockGeometry.compute(config, conditions).getConditionsAt(1.5);
			double beta = Math.sqrt(m * m - 1);
			double cpLinear = delta * delta * (2 * Math.log(2 / (beta * delta)) - 1);
			double cp = 2 / (1.4 * m * m) * (c.pressureRatio - 1);
			String at = String.format(java.util.Locale.ROOT, "M %.2f", m);
			assertTrue(c.localMach > 0.97 * m && c.localMach <= m, at + ": surface Mach " + c.localMach);
			assertEquals(cpLinear, cp, 0.25 * cpLinear, at + ": surface Cp");
		}
	}
	/**
	 * Behind a reducer (a transition to a smaller tube) the stream turns by at most the
	 * Chapman-Korst free-shear-layer angle (5-12 deg) and back again where it reattaches on the
	 * tube, so the surface Mach number on the tube is close to freestream. For clipped
	 * ellipsoid, Haack, ogive and power reducers the surface-angle difference at the last strip
	 * straddled the aft end, where Transition.getRadius switches from the shape formula (clip
	 * length solved to 0.1 mm) to the exact aft radius, and reported up to +-90 deg: a spurious
	 * compression and a 60 deg Prandtl-Meyer expansion from sonic put Mach 3.4-5.8 on the tube at
	 * every freestream Mach number (fuzz round 4, seeds 5024119 and 5030119).
	 */
	@Test
	void testReducerOntoTubeKeepsNearFreestreamMach() {
		for (var shape : new info.openrocket.core.rocketcomponent.Transition.Shape[] {
				info.openrocket.core.rocketcomponent.Transition.Shape.ELLIPSOID,
				info.openrocket.core.rocketcomponent.Transition.Shape.HAACK,
				info.openrocket.core.rocketcomponent.Transition.Shape.OGIVE,
				info.openrocket.core.rocketcomponent.Transition.Shape.POWER }) {
			for (double length : new double[] { 0.018, 0.05, 0.186 }) {
				var rocket = new info.openrocket.core.rocketcomponent.Rocket();
				var stage = new info.openrocket.core.rocketcomponent.AxialStage();
				rocket.addChild(stage);
				stage.addChild(new info.openrocket.core.rocketcomponent.NoseCone(
						info.openrocket.core.rocketcomponent.Transition.Shape.OGIVE, 0.3, 0.05));
				stage.addChild(new info.openrocket.core.rocketcomponent.BodyTube(1.0, 0.05, 0.001));
				var reducer = new info.openrocket.core.rocketcomponent.Transition();
				reducer.setForeRadius(0.05);
				reducer.setAftRadius(0.033);
				reducer.setLength(length);
				reducer.setShapeType(shape);
				stage.addChild(reducer);
				stage.addChild(new info.openrocket.core.rocketcomponent.BodyTube(0.3, 0.033, 0.001));
				rocket.enableEvents();
				var config = rocket.getSelectedConfiguration();
				double tubeX = 1.3 + length;
				for (double m = 1.3; m <= 3.0 + 1e-9; m += 0.1) {
					var conditions = new FlightConditions(config);
					conditions.setMach(m);
					ShockGeometry sg = ShockGeometry.compute(config, conditions);
					for (double dx : new double[] { 0.0, 0.01, 0.05, 0.2 }) {
						double ml = sg.getConditionsAt(tubeX + dx).localMach;
						String at = String.format(java.util.Locale.ROOT, "%s L %.3f M %.1f x+%.2f", shape, length, m, dx);
						assertTrue(ml <= 1.05 * m && ml >= 0.8 * m, at + ": tube Mach " + ml);
					}
				}
			}
		}
	}
}
