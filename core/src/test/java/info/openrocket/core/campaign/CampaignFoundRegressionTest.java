package info.openrocket.core.campaign;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Map;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.masscalc.MassCalculator;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.SymmetricComponent;
import info.openrocket.core.rocketcomponent.Transition;

/**
 * Defects found by the aero fuzz campaign ({@link AeroFuzzCampaignTest}), pinned on the random
 * rockets that exposed them. Runs in the default tier: no ORP_CAMPAIGN needed.
 */
public class CampaignFoundRegressionTest {

	@BeforeAll
	static void setup() {
		Campaign.installInjector();
	}

	/**
	 * Fuzz round 1: about 3 % of rockets with an ogive or parabolic nose threw an AssertionError at
	 * the first evaluation. SymmetricComponentCalc.isConicalNose sampled x = length * i / n, which
	 * at i == n can round one ulp past the length and trip Transition.Shape.getRadius's
	 * x <= length assertion. The throw then left the calculators' component maps half-built, so
	 * every later evaluation of the rocket failed with a NullPointerException.
	 */
	@ParameterizedTest
	@ValueSource(longs = { 1000013, 1000016, 1000039 })
	void noseFullnessSamplingStaysInsideTheNose(long seed) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		AeroProbe probe = new AeroProbe(b.rocket.getSelectedConfiguration());
		for (double mach : new double[] { 0.01, 0.012, 0.5, 2.0 }) {
			AeroProbe.Sample s = probe.eval(mach, 0, 0);
			assertFalse(s.threw, () -> "seed " + seed + " M " + mach + ": " + s.error);
			assertTrue(s.finite(), () -> "seed " + seed + " M " + mach + ": " + s);
		}
	}

	/**
	 * Fuzz round 1: tube-fin rockets' xCP and Cmq stepped at exactly M 0.5 and M 2. Upstream's
	 * TubeFinSetCalc never computed its CP interpolation polynomial, so between those Mach numbers
	 * the tube CP sat at the leading edge.
	 */
	@ParameterizedTest
	@ValueSource(longs = { 1004814, 1001116 })
	void tubeFinCPIsContinuousAcrossTheBlendWindow(long seed) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		AeroProbe probe = new AeroProbe(b.rocket.getSelectedConfiguration());
		for (double edge : new double[] { 0.5, 2.0 }) {
			AeroProbe.Sample lo = probe.eval(edge - 0.002, 0, 0), hi = probe.eval(edge + 0.002, 0, 0);
			double step = Math.abs(hi.xcp - lo.xcp) / b.length;
			assertTrue(step < 0.003, () -> "seed " + seed + " xCP step " + step + " L across M " + edge);
		}
	}

	/** Relative CNa change between two Mach numbers (the fuzz flags more than 3 % per 0.002). */
	private static double cnaStep(long seed, double machA, double machB) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		AeroProbe probe = new AeroProbe(b.rocket.getSelectedConfiguration());
		AeroProbe.Sample a = probe.eval(machA, 0, 0), c = probe.eval(machB, 0, 0);
		return Math.abs(c.cna - a.cna) / Math.max(Math.abs(a.cna), Math.abs(c.cna));
	}

	/**
	 * Fuzz round 2: fins behind a shaped nose (ellipsoid, Haack, power) stepped in CNa by 50-180 %
	 * at the Mach number where the equivalent-cone tip shock attaches (M 1.19 for an L/D 2
	 * ellipsoid). ShockGeometry let the subsonic flow behind a detached tip shock run along the
	 * whole nose without expanding, while just above detachment the same nose expanded it by the
	 * full tip angle, so the local Mach at the fins jumped from about 1.0 to 1.5.
	 */
	@ParameterizedTest
	@CsvSource({ "1000256, 1.192, 1.194", "1000827, 1.266, 1.268", "1001090, 1.506, 1.508" })
	void shapedNoseReExpandsBehindADetachedTipShock(long seed, double machA, double machB) {
		double step = cnaStep(seed, machA, machB);
		assertTrue(step < 0.01, () -> "seed " + seed + " CNa step " + step + " across M " + machA + "-" + machB);
	}

	/**
	 * Fuzz round 2: fins behind a reducer or flare stepped in CNa by 10-20 % where the
	 * compression onto the next tube passed the maximum deflection angle: ShockGeometry switched
	 * from the weak oblique shock (M2 about 0.97) straight to a normal shock (M2 0.48 at M 2.9).
	 */
	@ParameterizedTest
	@CsvSource({ "1000057, 1.588, 1.590", "1000198, 1.296, 1.298", "1000621, 1.158, 1.160" })
	void compressionShockIsContinuousThroughDetachment(long seed, double machA, double machB) {
		double step = cnaStep(seed, machA, machB);
		assertTrue(step < 0.015, () -> "seed " + seed + " CNa step " + step + " across M " + machA + "-" + machB);
	}

	/**
	 * Fuzz round 2: at M 4-10, fins behind an ellipsoid, Haack, power or parabolic reducer (whose
	 * aft end is vertical) halved or doubled their CNa in one Mach step. ShockGeometry followed
	 * the vertical face by Prandtl-Meyer past the vacuum limit (M ~ 1e5, or a skipped turn one
	 * step later) and recompressed through a 90 deg normal shock, leaving a local Mach of 0 or
	 * about 3. The stream now separates at the Chapman-Korst turning angle.
	 */
	@ParameterizedTest
	@CsvSource({ "1001631, 7.714, 7.716", "1001969, 8.860, 8.862", "1001701, 4.084, 4.086" })
	void streamSeparatesFromASteepAftFacingSurface(long seed, double machA, double machB) {
		double step = cnaStep(seed, machA, machB);
		assertTrue(step < 0.01, () -> "seed " + seed + " CNa step " + step + " across M " + machA + "-" + machB);
	}

	/** Largest relative change of CNa and of Cmq between adjacent Mach points of a sweep. */
	private static double[] worstSteps(long seed, double machA, double machB, double step) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		AeroProbe probe = new AeroProbe(b.rocket.getSelectedConfiguration());
		double[] worst = new double[2];
		AeroProbe.Sample prev = probe.eval(machA, 0, 0);
		int n = (int) Math.round((machB - machA) / step);
		for (int i = 1; i <= n; i++) {
			AeroProbe.Sample s = probe.eval(Math.round((machA + i * step) * 1e6) / 1e6, 0, 0);
			worst[0] = Math.max(worst[0], Math.abs(s.cna - prev.cna) / Math.max(Math.abs(s.cna), Math.abs(prev.cna)));
			worst[1] = Math.max(worst[1], Math.abs(s.cmq - prev.cmq) / Math.max(Math.abs(s.cmq), Math.abs(prev.cmq)));
			prev = s;
		}
		return worst;
	}

	/**
	 * Fuzz round 4: fins close behind a nose or a reducer changed CNa and Cmq by 3-12 % per
	 * 0.002 of Mach just above M 1 (most of the 2,788 continuity findings in 48,000 rockets, at
	 * M 1.02-1.05). ShockGeometry's station Mach behind the first convex turn is that of a fully
	 * expanded stream already at M 1.001 (3.44 at the fins of seed 5024119) and was blended in
	 * linearly over M 1.0-1.1, so the fins went from M 1.0 to 1.3 within 0.012 of freestream
	 * Mach. FinSetCalc now fades the station correction in over M 1-1.3 with zero slope at M 1.
	 */
	@ParameterizedTest
	@ValueSource(longs = { 9000628, 9000887, 9001031, 9001188, 9001343 })
	void finLocalMachIsFadedInAcrossTheTransonicBand(long seed) {
		double[] w = worstSteps(seed, 1.0, 1.3, 0.002);
		assertTrue(w[0] < 0.03 && w[1] < 0.03, () -> "seed " + seed + " CNa step " + w[0] + " Cmq step " + w[1]);
	}

	/** Seed 5024119: CNa fell 25 % from M 1.000 to 1.010 (11 % in one step at M 1.004). */
	@Test
	void finLocalMachHasNoOnsetJumpAtSonic() {
		double[] w = worstSteps(5024119, 1.0, 1.012, 0.002);
		assertTrue(w[0] < 0.01 && w[1] < 0.01, () -> "CNa step " + w[0] + " Cmq step " + w[1]);
	}

	/**
	 * Fuzz round 4: for cones under about 1.5 deg the Taylor-Maccoll root search reports a
	 * detached shock or the strong (normal-shock) root, because the weak root lies within its
	 * tolerance of the Mach angle. ShockGeometry took that at face value for the nose shock:
	 * the 0.9 deg equivalent cone of seed 9003043's long blunt-truncated nose (r_f / r = 0.78,
	 * L/D 7.2) gave a surface Mach of 0.65 up to M 1.650 and 1.65 from M 1.652, and the fin
	 * CNa jumped by 15 % in that step. The nose shock now uses slender-cone theory wherever
	 * a wedge of the tip angle is attached and the solver fails (at most 1.2 % per step over
	 * M 1.2-1.8).
	 */
	@Test
	void slenderNoseConeTakesTheWeakShock() {
		double[] w = worstSteps(9003043, 1.2, 1.8, 0.002);
		assertTrue(w[0] < 0.02 && w[1] < 0.02, () -> "CNa step " + w[0] + " Cmq step " + w[1]);
	}

	/**
	 * Fuzz round 6 (144,000 rockets): fin sets changed CNa by up to 7 % and pitch damping by up
	 * to 9 % in one 0.002 step of Mach, at any Mach number from 1.3 to 9.6 (43 Cmq and 9 CNa
	 * findings on 24 rockets; Cmq is the most sensitive where the fins sit near the centre of
	 * gravity). FinSetCalc.planformStationMach sampled the body flow at 4 points per
	 * chord, carried out along the Mach lines, and each time a sample crossed the Mach line of
	 * the nose tip (where the surface Mach number jumps from freestream to the cone value) or
	 * of a corner, the panel Mach number stepped by six to seven times its smooth change. The
	 * chord average is now the exact integral of the piecewise-linear station values.
	 */
	@ParameterizedTest
	@CsvSource({ "18024957, 2.60, 2.85", "18044400, 1.45, 1.60", "13039119, 1.25, 1.42", "19021107, 1.90, 2.30",
			"13047274, 1.95, 2.12", "18037170, 2.85, 3.42", "13036883, 3.54, 3.60", "19003145, 8.96, 9.04",
			"18032324, 9.58, 9.62", "13042203, 7.35, 7.39", "19003534, 1.30, 1.36" })
	void finPanelAverageIsContinuousAcrossBodyWaves(long seed, double machA, double machB) {
		double[] w = worstSteps(seed, machA, machB, 0.002);
		assertTrue(w[0] < 0.025 && w[1] < 0.025, () -> "seed " + seed + " CNa step " + w[0] + " Cmq step " + w[1]);
	}

	/**
	 * Fuzz round 6: the fins behind a blunt-truncated nose (a 39 deg equivalent cone) stepped by
	 * 1.3-3.2 % in CNa and up to 4.6 % in Cmq at the Mach number where the nose shock detaches (seeds 13029003 at M
	 * 1.66, 19030287 at M 1.71; the same as lane D's open seeds 5022553, 5012090 and 5032844).
	 * ShockGeometry put the surface stream through the full normal shock past detachment, so
	 * the total pressure of the recovered stream along the body jumped there. It is now carried
	 * continuously from the attached cone shock to the normal shock of a 90 deg face, with the
	 * Modified Newtonian surface pressure that the nose drag already uses.
	 */
	@ParameterizedTest
	@CsvSource({ "13029003, 1.60, 1.72", "19030287, 1.65, 1.78", "5022553, 1.55, 1.80", "5012090, 1.55, 1.80",
			"5032844, 1.55, 1.80" })
	void finsBehindABluntNoseAreContinuousThroughShockDetachment(long seed, double machA, double machB) {
		double[] w = worstSteps(seed, machA, machB, 0.002);
		assertTrue(w[0] < 0.01 && w[1] < 0.01, () -> "seed " + seed + " CNa step " + w[0] + " Cmq step " + w[1]);
	}

	/**
	 * Largest Cmq over a Mach sweep at alpha 0 (it must stay negative: damping) and the largest
	 * relative change of Cmq between adjacent points, {max Cmq, worst step, Mach of max Cmq}.
	 */
	private static double[] cmqSweep(long seed, double machA, double machB, double step) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		AeroProbe probe = new AeroProbe(b.rocket.getSelectedConfiguration());
		double[] out = { Double.NEGATIVE_INFINITY, 0, Double.NaN };
		AeroProbe.Sample prev = null;
		int n = (int) Math.round((machB - machA) / step);
		for (int i = 0; i <= n; i++) {
			AeroProbe.Sample s = probe.eval(Math.round((machA + i * step) * 1e6) / 1e6, 0, 0);
			if (s.cmq > out[0]) {
				out[0] = s.cmq;
				out[2] = s.mach;
			}
			if (prev != null) {
				out[1] = Math.max(out[1],
						Math.abs(s.cmq - prev.cmq) / Math.max(Math.abs(s.cmq), Math.abs(prev.cmq)));
			}
			prev = s;
		}
		return out;
	}

	/**
	 * Fuzz round 8 (144,000 rockets, after the linear-theory pitch damping of lane P): free-form
	 * and elliptical fin sets that straddle the CG anti-damped near M 1.1 (seed 25003295: Cmq -0.69
	 * at M 1.076, +1.76 at M 1.100, -2.1 at M 1.112, with a kink at M 1.1). The linear-theory
	 * pitch-rate terms (SupersonicFinDamping) are a quadratic in the pitch centre that is negative
	 * everywhere only together with the strip term at the planform's own linear-theory center of
	 * pressure; the strip term used Barrowman's mean-chord CP, 0.2-0.3 root chords from that of the
	 * taper-0 trapezoid these planforms are read as, and the cross term turned the quadratic
	 * positive for a pitch centre inside the chord. The chord terms now take the pitch centre's
	 * distance from the CP the strip term uses.
	 */
	@ParameterizedTest
	@ValueSource(longs = { 25003295, 25005361, 27010320, 27010385, 27033818, 27036769, 27024695 })
	void finsStraddlingTheCGDampNearMach1(long seed) {
		double[] r = cmqSweep(seed, 0.9, 1.4, 0.002);
		assertTrue(r[0] < 0, () -> "seed " + seed + " Cmq " + r[0] + " at M " + r[2]);
		assertTrue(r[1] < 0.02, () -> "seed " + seed + " Cmq step " + r[1]);
	}

	/**
	 * Fuzz round 8: long rockets with a blunt-truncated nose anti-damped at hypersonic Mach (seeds
	 * 26008857 from M 6.45, 25042221 from M 9.48). The slender-body apparent mass of the body tubes
	 * ahead of the CG (+270 and +1490, at any supersonic Mach) took the cross-flow mass rho S of the
	 * full cross-section, while the model's nose lift is that of the annulus only (the flat face
	 * carries none), so half of the tube term, the reaction to the forebody lift, was unbalanced;
	 * the fin damping falls as 1 / beta and crossed it. The tube's cross-flow mass is now the one
	 * the modelled forebody lift put into the stream (Munk's momentum theorem).
	 */
	@ParameterizedTest
	@ValueSource(longs = { 26008857, 25042221 })
	void bluntNosedBodiesDampAtHypersonicMach(long seed) {
		double[] r = cmqSweep(seed, 1.1, 10.0, 0.01);
		assertTrue(r[0] < 0, () -> "seed " + seed + " Cmq " + r[0] + " at M " + r[2]);
		double[] fine = cmqSweep(seed, 6.3, 6.6, 0.002);
		assertTrue(fine[1] < 0.02, () -> "seed " + seed + " Cmq step " + fine[1]);
	}

	/** Largest relative change of CD between adjacent points of a Mach sweep at alpha 0. */
	private static double worstCDStep(long seed, double machA, double machB, double step) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		AeroProbe probe = new AeroProbe(b.rocket.getSelectedConfiguration());
		double worst = 0;
		AeroProbe.Sample prev = probe.eval(machA, 0, 0);
		int n = (int) Math.round((machB - machA) / step);
		for (int i = 1; i <= n; i++) {
			AeroProbe.Sample s = probe.eval(Math.round((machA + i * step) * 1e6) / 1e6, 0, 0);
			worst = Math.max(worst, Math.abs(s.cd - prev.cd) / Math.max(Math.abs(s.cd), Math.abs(prev.cd)));
			prev = s;
		}
		return worst;
	}

	/**
	 * Fuzz round 5: the afterbody wave drag (AfterbodyWaveDrag, round 4) gave contracting
	 * transitions with a near-vertical end (power, Haack, ellipsoid shapes of small parameter)
	 * pressure drag coefficients of 1-50 and made the rocket's CD step by 3-9 % per 0.002 of Mach
	 * (167 findings on 15 of 48,000 rockets, all Transition pressure). Linear theory had been
	 * applied to slopes of order 10 and to the Mach waves of steep kinks ahead of the afterbody
	 * (seed 12043402: CD 12.6 at M 1.218, 7.1 at M 1.232; seed 12015431: steps at M 2.67 and 3.84
	 * as the Mach wave of a short steep shoulder swept the boattail; seed 12033035: CD 0.54 to
	 * 1.26 over M 0.926-0.950). The sources and pressures are now those of the dividing
	 * streamline (slope at most 1/2) and each cell's pressure is bounded by the vacuum and
	 * stagnation values. Seeds 16001615 and 16007538 are from the 8,000-rocket check block
	 * (CAMPAIGN_SEED 16000000) run before the fix; 16007538 (a blunt power-0.12 nose 2.6 calibers
	 * ahead of a conical boattail) stepped by 11 % per 0.002 at M 5.7.
	 */
	@ParameterizedTest
	@ValueSource(longs = { 12003416, 12005110, 12007651, 12009630, 12010870, 12015431, 12016636, 12024903,
			12025624, 12033035, 12034638, 12039835, 12041577, 12043402, 12043823, 16001615, 16007538 })
	void afterbodyWaveDragIsContinuousInMach(long seed) {
		double transonic = worstCDStep(seed, 0.85, 1.35, 0.002);
		assertTrue(transonic < 0.03, () -> "seed " + seed + " CD step " + transonic + " over M 0.85-1.35");
		double[][] windows = seed == 12015431 ? new double[][] { { 2.60, 2.75 }, { 3.80, 3.90 } }
				: seed == 16007538 ? new double[][] { { 5.60, 5.75 } } : new double[0][];
		for (double[] w : windows) {
			double step = worstCDStep(seed, w[0], w[1], 0.002);
			assertTrue(step < 0.03, () -> "seed " + seed + " CD step " + step + " over M " + w[0] + "-" + w[1]);
		}
	}

	/**
	 * Fuzz round 6: the CD of seed 13045112 (a 14 mm rocket with a blunt clipped-ellipsoid nose)
	 * fell by 47 % over M 4.20-4.25 and rose again behind, 3.4 % per 0.002 of Mach. Transition
	 * solves the clip length to 0.1 mm, so its profile missed the fore radius and the first
	 * shock-expansion strip dipped; the march started from the undisturbed stream there and
	 * followed the next strip's 68.6 deg compression isentropically as soon as the freestream
	 * Prandtl-Meyer angle exceeded it. SymmetricComponentCalc re-clips the profile exactly.
	 */
	@Test
	void clippedBluntNoseDragIsContinuousInMach() {
		double step = worstCDStep(13045112, 4.10, 4.40, 0.002);
		assertTrue(step < 0.01, () -> "CD step " + step);
	}

	/**
	 * Fuzz round 5 (see above): the pressure drag of a contracting transition, the weighted sum
	 * of the afterbody wave drag and the separated (base) charge, stays below the vacuum value
	 * 2 / (gamma M^2) on its annulus (the pressure on it cannot fall below zero).
	 */
	@ParameterizedTest
	@ValueSource(longs = { 12003416, 12015431, 12033035, 12039835, 12043402, 12043823 })
	void contractingTransitionPressureDragIsBelowTheVacuumLimit(long seed) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		FlightConfiguration config = b.rocket.getSelectedConfiguration();
		AeroProbe probe = new AeroProbe(config);
		for (double mach : new double[] { 1.0, 1.1, 1.218, 1.5, 2.0, 2.672, 3.844, 6.0 }) {
			FlightConditions conditions = probe.conditions(mach, 0, 0);
			Map<RocketComponent, AerodynamicForces> forces = new BarrowmanCalculator().getForceAnalysis(config,
					conditions, new WarningSet());
			for (Map.Entry<RocketComponent, AerodynamicForces> e : forces.entrySet()) {
				if (!(e.getKey() instanceof Transition t) || !(t.getAftRadius() < t.getForeRadius())) {
					continue;
				}
				double annulus = Math.PI * (t.getForeRadius() * t.getForeRadius() - t.getAftRadius() * t.getAftRadius());
				double vacuum = 2 / (1.4 * mach * mach) * annulus / conditions.getRefArea();
				double cd = e.getValue().getPressureCD();
				assertTrue(cd <= vacuum * (1 + 1e-9),
						() -> "seed " + seed + " " + t.getName() + " M " + mach + ": pressure CD " + cd + " > vacuum " + vacuum);
			}
		}
	}

	/**
	 * Fuzz round 2: an ogive transition between equal radii (seed 1000704, OGIVE interstage
	 * 0.1428 -> 0.1428 m) had a longitudinal inertia of -1.12 and the mass calculation threw
	 * BugException "negative inertia value". SymmetricComponent took each slice's inertia as
	 * the difference of two enclosing cones of height ~ 1 / (r2 - r1), which cancels
	 * catastrophically for a near-cylindrical slice.
	 */
	@Test
	void nearCylindricalTransitionHasPositiveInertia() {
		RandomRocketFactory.Built b = RandomRocketFactory.build(1000704);
		for (RocketComponent c : b.rocket) {
			if (c instanceof SymmetricComponent) {
				assertTrue(c.getLongitudinalUnitInertia() >= 0, () -> c + " Ilong " + c.getLongitudinalUnitInertia());
				assertTrue(c.getRotationalUnitInertia() >= 0, () -> c + " Irot " + c.getRotationalUnitInertia());
			}
		}
		assertDoesNotThrow(() -> MassCalculator.calculateLaunch(b.rocket.getSelectedConfiguration()));
	}

	/**
	 * Fuzz round 2: behind the vertical end of an ellipsoid shoulder the shock-expansion march
	 * expanded a M 6 stream past the Prandtl-Meyer vacuum limit (M -> Infinity, p = 0); the
	 * stations behind it went Infinity/NaN and the aft fin set took a NaN CNa, so the rocket's
	 * CNa, xCP and Croll were NaN at 14 Mach numbers between 6.06 and 9.32 (seed 1001202).
	 */
	@ParameterizedTest
	@ValueSource(doubles = { 6.062, 6.5, 7.3, 8.0, 9.324 })
	void steepShoulderLeavesFinCNaFinite(double mach) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(1001202);
		AeroProbe probe = new AeroProbe(b.rocket.getSelectedConfiguration());
		for (int k = -5; k <= 5; k++) {
			AeroProbe.Sample s = probe.eval(mach + 0.002 * k, 0, 0);
			assertTrue(s.finite() && Double.isFinite(s.xcp) && !s.clamped, () -> "seed 1001202: " + s);
		}
	}

	/**
	 * Fuzz round 2: the output sanitizer clamped CN at a fixed 100 (and Cm at 5000, CD at 10
	 * near alpha 0), flagging 457 of 2000 random rockets with FORCE_COEFFICIENT_CLAMPED. The
	 * raw values were physical: broadside crossflow of a fineness-64 airframe (1000000,
	 * 1000049), tube fins six body radii across (1000143), a pod-and-booster cluster on a
	 * 14 mm core (1001683). The ceilings now scale with the rocket's planform and frontal area.
	 */
	@ParameterizedTest
	@CsvSource({ "1000000, 2.0, 90", "1000049, 0.3, 90", "1000049, 2.0, 90", "1000143, 0.05, 14",
			"1000143, 1.2, 90", "1001683, 1.038, 0" })
	void physicalBroadsideCoefficientsAreNotClamped(long seed, double mach, double aoaDeg) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		AeroProbe.Sample s = new AeroProbe(b.rocket.getSelectedConfiguration()).eval(mach, Math.toRadians(aoaDeg), 0);
		assertTrue(s.finite(), () -> "seed " + seed + ": " + s);
		assertFalse(s.clamped, () -> "seed " + seed + ": " + s);
	}

	/**
	 * Fuzz round 2: Barrowman's supersonic fin CP (A beta - 0.67) / (2 A beta - 1) is singular
	 * at A beta = 0.5, and reached the M 0.5-2 polynomial through f(2). Low-aspect-ratio fins
	 * put the rocket CP up to ten rocket lengths ahead of the nose (seed 1000764: xCP = -105 m
	 * on a 10.6 m rocket at M 1.2; seed 1000060: -5.9 m on 1.06 m at M 1.5), which only the
	 * sanitizer's old fixed Cm clamp flagged.
	 */
	@ParameterizedTest
	@ValueSource(longs = { 1000060, 1000764 })
	void lowAspectRatioFinCPStaysOnTheRocket(long seed) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		AeroProbe probe = new AeroProbe(b.rocket.getSelectedConfiguration());
		for (double mach : new double[] { 1.038, 1.2, 1.5, 2.0, 3.0 }) {
			for (double aDeg : new double[] { 1, 14, 20 }) {
				AeroProbe.Sample s = probe.eval(mach, Math.toRadians(aDeg), 0);
				assertTrue(s.xcp > -0.25 * b.length && s.xcp < 1.25 * b.length,
						() -> "seed " + seed + " L " + b.length + ": " + s);
			}
		}
	}

	/**
	 * Fuzz round 2: reversed (base-first) flight. At alpha = 180 deg the flow is axial again, so
	 * no component may carry a normal force; fins used to keep their stall-plateau CN all the
	 * way to 180 deg.
	 */
	@ParameterizedTest
	@ValueSource(longs = { 1000000, 1000049, 1000143, 1001202 })
	void noNormalForceInAxialReversedFlow(long seed) {
		RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
		AeroProbe probe = new AeroProbe(b.rocket.getSelectedConfiguration());
		for (double mach : new double[] { 0.3, 2.0 }) {
			AeroProbe.Sample s = probe.eval(mach, Math.PI, 0);
			assertTrue(s.finite() && !s.clamped && s.cd > 0, () -> "seed " + seed + ": " + s);
			assertTrue(Math.abs(s.cn) < 1e-9, () -> "seed " + seed + " CN at 180 deg: " + s);
		}
	}
}
