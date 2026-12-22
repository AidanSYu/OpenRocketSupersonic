package info.openrocket.core.aerodynamics;

import static info.openrocket.core.util.MathUtil.pow2;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.DoubleBinaryOperator;

import info.openrocket.core.aerodynamics.barrowman.BoattailBasePressure;
import info.openrocket.core.aerodynamics.barrowman.RocketComponentCalc;
import info.openrocket.core.aerodynamics.barrowman.SymmetricComponentCalc;
import info.openrocket.core.models.atmosphere.AtmosphericConditions;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.ComponentAssembly;
import info.openrocket.core.rocketcomponent.ExternalComponent;
import info.openrocket.core.rocketcomponent.ExternalComponent.Finish;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.InstanceContext;
import info.openrocket.core.rocketcomponent.InstanceMap;
import info.openrocket.core.rocketcomponent.LaunchLug;
import info.openrocket.core.rocketcomponent.RailButton;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.SymmetricComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.CoordinateIF;
import info.openrocket.core.util.MathUtil;
import info.openrocket.core.util.ModID;
import info.openrocket.core.util.PolyInterpolator;
import info.openrocket.core.util.Reflection;

/**
 * Drag portion of the extended Barrowman aerodynamic calculator.
 */
public class BarrowmanDragCalculator implements DragCalculator {

	private static final String BARROWMAN_PACKAGE = "info.openrocket.core.aerodynamics.barrowman";
	private static final String BARROWMAN_SUFFIX = "Calc";

	private final WarningSet ignoreWarningSet = new WarningSet();

	private Map<RocketComponent, RocketComponentCalc> calcMap = null;

	private static final double[] axialDragPoly1;
	private static final double[] axialDragPoly2;

	/** Lower edge of transonic base drag blend region (Mach). */
	private static final double BASE_BLEND_LOW = 0.85;
	/**
	 * Upper edge of transonic base drag blend region (Mach).
	 * <p>
	 * Moved from 1.30 → 1.50 (Hart RM L52E06 re-anchor, 2026-04-17) so the
	 * polynomial holds the plateau through M ≈ 1.30 before joining the
	 * Devan-Ashwood M > 2.7 asymptote, matching Hart NACA RM L52E06 free-flight
	 * finless free-flight data (CDB ≈ 0.250 at M=1.30).  See
	 * paper/data/csv/naca_rm_l52e06_base_drag.csv for the Hart anchor.
	 * Devan-Ashwood A/B constants are NOT modified (still A-level for M > 2.7
	 * TN 3393 validation).
	 */
	private static final double BASE_BLEND_HIGH = 1.5;
	/** Mid-Mach anchor point inside the transonic blend (Hart L52E06 free-flight). */
	private static final double BASE_BLEND_MID = 1.3;
	/**
	 * Base CD value at BASE_BLEND_MID (M=1.30).  Hart L52E06 ConfigA reads
	 * 0.250 ± 0.013 at M=1.30; this anchor is set slightly below the Hart
	 * value to respect C1 continuity with the Devan-Ashwood handoff at M=1.50
	 * without overshooting the peak band (peak stays at 0.259 at M=1.15).
	 */
	private static final double BASE_CD_AT_MID = 0.230;
	/** Peak Mach inside the transonic blend. */
	private static final double BASE_PEAK_MACH = 1.05;
	/** Base CD peak value (within Hart ±0.01 and Peck ±0.015 scatter at M≈1.05). */
	private static final double BASE_CD_PEAK = 0.25;
	/** C1-continuous polynomial for base drag in the transonic blend region. */
	private static final double[] baseDragTransonicPoly;

	/**
	 * Devan-Ashwood supersonic base drag correlation constants.
	 * <p>
	 * Cd_base = BASE_DRAG_A + BASE_DRAG_B / M² for M >= BASE_BLEND_HIGH.
	 * <p>
	 * At high Mach the base pressure coefficient asymptotes to a nonzero constant
	 * (~0.064) rather than decaying to zero as the simpler 0.25/M model predicts.
	 * Fitted to turbulent cylindrical afterbody data from Devan & Ashwood (1961,
	 * NASA TN D-721) and Hoerner "Fluid-Dynamic Drag" Ch. 3.
	 */
	private static final double BASE_DRAG_A = 0.064;
	private static final double BASE_DRAG_B = 0.186;

	/**
	 * Turbulent base pressure of cylindrical bodies, p_b / p_inf = exp(-BASE_PRESSURE_DECAY (M - BASE_PRESSURE_MACH))
	 * ({@link AblationConfig#exponentialBasePressure}). Least-squares fit to the 33 measured points at
	 * M 1.45-3.85 of Love, NACA RM L53C02 (1953) Fig. 21 (10 deg cone-cylinders, turbulent boundary layer;
	 * paper/data/csv/love_rm_l53c02_fig21_points.csv), standard errors 0.023 and 0.059. The form tends to
	 * vacuum from above, so it needs no bound at high Mach.
	 */
	static final double BASE_PRESSURE_DECAY = 0.4016;
	static final double BASE_PRESSURE_MACH = 0.6498;

	/**
	 * Finned-body base drag augmentation constants.
	 * Fins at or near the aft base disrupt the smooth near-wake recompression,
	 * creating corner vortices and shock-wake interaction that increases base
	 * suction.  Experimental data (Basic Finner ADA636861, Hoerner Ch. 16,
	 * USAF DATCOM 4.6.3.2) consistently shows 40-60% higher base drag for
	 * 4-fin configurations at M 1.5-3 compared to smooth cylindrical afterbodies.
	 *
	 * The augmentation factor is: 1 + FINNED_BASE_K * (nFins/4) * f(M)
	 * where f(M) ramps from 0 at M=0.8 to 1.0 at M=1.3, then decays as 1/M
	 * above M=3.0 (fins become progressively submerged in the body shock cone).
	 *
	 * FINNED_BASE_K is calibrated against the Basic Finner (ADA636861):
	 * 4 rectangular fins with span/radius = 2.0 produce ~50% augmentation at M=2.
	 */
	private static final double FINNED_BASE_K = 0.55;
	// The rounded-fin (1.00) and fin-can sleeve (1.35) scales are corpus-sized; their values live in
	// AblationConfig (roundedFinnedBaseK, finCanSleeveBaseK) so cross-validation can refit them.
	/** Mach where the rounded-fin base scale starts handing back to FINNED_BASE_K. */
	private static final double ROUNDED_FIN_FADE_LOW = 1.2;
	/** Mach where the rounded-fin base scale has fully handed back to FINNED_BASE_K. */
	private static final double ROUNDED_FIN_FADE_HIGH = 1.4;
	/**
	 * Mach band in which the finned-base augmentation sets in when
	 * {@link AblationConfig#finnedBaseSubsonicAugmentation} is off: none up to M 1.3, the top of
	 * Hart's free flights (NACA RM L52E06), in which fins lowered the base drag; full from M 1.5,
	 * where Spahr &amp; Dickey (NACA TN 2360) measured fins raising it.
	 */
	static final double FINNED_BASE_ONSET_LOW = 1.3;
	static final double FINNED_BASE_ONSET_HIGH = 1.5;

	/**
	 * Supersonic base-pressure decrement of fins whose trailing edges are at the base, from their
	 * trailing-edge expansion ({@link AblationConfig#finnedBaseTrailingEdgeLaw}):
	 * <pre>
	 *   -dCp_b = K_TE theta_TE (n / 4) cos^2(Lambda_TE) / (M^2 - 1)
	 * </pre>
	 * theta_TE is the turning of the surface flow at the fin trailing edge: 2 t/c for a biconvex
	 * section, atan(t / (2 x3)) for a bevel of length x3, and for a blunt trailing edge the turn to
	 * its two-dimensional base pressure ({@link #trailingEdgeAngle}). Linear theory makes the
	 * trailing-edge pressure -2 theta_TE / beta, and its influence on the dead-air region of the body
	 * base falls with the Mach angle, giving the 1/beta^2 form. K_TE = 0.87 is the least-squares fit
	 * of Love, NACA RM L53C02 (1953), Fig. 33: four unswept circular-arc fins of 0, 5 and 10 %
	 * thickness with their trailing edges at the base of an ogive-cylinder, span 3.6 body diameters,
	 * turbulent boundary layer, M 1.50, 2.00 (Spahr &amp; Dickey data, ref. 30) and 2.41; the five
	 * points fit within 0.008 in Cp_b. The sweep factor is simple-sweep theory for the trailing edge;
	 * it reproduces the RM-10's 60-deg swept fins (Love Fig. 34) within 0.006. theta_TE is held at
	 * the 0.2 rad of the thickest fin measured (10 % biconvex); n/4 scales the four-fin data to other
	 * fin counts. The blunt trailing edge is an extension of the same mechanism, not fitted: the
	 * Basic Finner (ADA636861), whose fins end bluntly, checks it.
	 */
	static final double FINNED_BASE_TE_K = 0.87;
	/** Largest trailing-edge angle in Love's data (10 % circular arc, 2 t/c). */
	static final double FINNED_BASE_TE_MAX_ANGLE = 0.2;
	/** Lowest Mach number of Love's data; below it the law is held at its M 1.5 value. */
	static final double FINNED_BASE_TE_MIN_MACH = 1.5;

	// ==================== Boundary-layer thickness effect on base drag ====================
	//
	// A thicker approaching boundary layer RAISES base pressure and so LOWERS base
	// drag: the low-momentum BL fluid feeds the dead-air region and weakens the
	// shear-layer entrainment that sets the base suction.
	//   - Subsonic: Hoerner "Fluid-Dynamic Drag" (1965) Ch. 3, CDb = 0.029/sqrt(CDf):
	//     base drag falls as forebody friction (BL thickness) grows.
	//   - Supersonic: Chapman-Korst dead-air theory and ESDU 77021 Fig. 4, base
	//     drag falls roughly as 1 - k*sqrt(theta/R) (ChapmanKorstBaseDrag.blReduction).
	//
	// The Devan-Ashwood / Hart base drag curve used here is an empirical fit that
	// already contains the BL of its calibration models, so the correction is
	// applied relative to that calibration thickness and only when the rocket's BL
	// is thicker than it. It is ramped in through the transonic window so the
	// subsonic base drag (identical to upstream OpenRocket) is unchanged.
	//
	// This replaces the former corpus-tuned "THICK_BL" multiplier (up to x1.8),
	// which had the opposite, unphysical sign.

	/**
	 * Momentum thickness / radius of the base-drag calibration bodies: the
	 * NACA TN 3393 (Reller &amp; Hamaker 1955) cylinder afterbodies, x/R ~ 10 at
	 * Re_x ~ 5e6, with the flat-plate turbulent theta/x = 0.036/Re_x^0.2.
	 */
	private static final double BL_REFERENCE_THETA_OVER_R = 0.0165;
	/** Lower edge of the Mach ramp for the BL base-drag correction. */
	private static final double BL_BASE_MACH_LOW = 0.9;
	/** Upper edge of the Mach ramp (full Chapman-Korst correction). */
	private static final double BL_BASE_MACH_HIGH = 1.1;

	// ==================== Compressible skin friction blend ====================

	/** Lower edge of the subsonic -> Van Driest II blend (Mach). */
	private static final double CF_BLEND_LOW = 0.9;
	/** Upper edge of the subsonic -> Van Driest II blend (Mach). */
	private static final double CF_BLEND_HIGH = 1.1;

	// ==================== Slender-Body Supersonic Pressure Drag (Fix C) ====================
	//
	// Smooth cylindrical body tubes return Cdp = 0 in classical Barrowman
	// treatment (SymmetricComponentCalc line 422-423). At M>1 this is a
	// truncation: a long cylindrical body radiates weak shock systems driven
	// by boundary-layer displacement growth, surface imperfections (joints,
	// fasteners, paint ridges), and viscous-inviscid interaction with the
	// nose-body shoulder shock. Hoerner (1965) Ch. 17 and Tanner (1984)
	// document non-zero body pressure drag on long cylindrical afterbodies
	// at supersonic speeds (Cdp ~ 0.02-0.05 for L/D=20-40 at M=1-3).
	//
	// Calibration: B-level. Linear-in-L/D-excess functional form chosen to
	// match the scale of the Raven/Rabia/Kinsel ORP-specific residuals. Gates
	// on body L/D > 15 and M > 1.05 protect short-body and subsonic cases.
	// Mach decay above M=3 reflects the shrinking Mach cone reducing the
	// effective shock-radiator area.
	//
	// 2026-10 audit: OFF by default (AblationConfig.slenderBodyPressureDrag). The constant was
	// sized to corpus residuals, and Hoerner (1965) Ch. XVII-XVIII contain no such term: they
	// book the cylindrical portion of a supersonic body as skin friction only (Hoerner 1965,
	// p. 18-6, fin-stabilized body at M 10, "turbulent flow along the cylindrical portion"). Basic Finner and RM-10
	// (L/D < 15) never exercised it. Turning it off lowers SimVReal MAE 5.64% -> 5.15%.

	private static final double SLENDER_BODY_K = 0.0025;
	private static final double SLENDER_BODY_LD_THRESHOLD = 15.0;
	private static final double SLENDER_BODY_LD_EXCESS_CAP = 25.0;
	private static final double SLENDER_BODY_MACH_LOW = 1.05;
	private static final double SLENDER_BODY_MACH_HIGH = 1.3;
	private static final double SLENDER_BODY_MACH_DECAY_START = 3.0;
	private static final double SLENDER_BODY_MACH_DECAY_END = 5.0;

	/** Sutherland's law constant for air (K), for viscosity ratios. */
	private static final double S_SUTHERLAND = 110.4;

	/** Turbulent recovery factor: Pr^(1/3) with Pr ≈ 0.71 for air. */
	private static final double TURBULENT_RECOVERY_FACTOR = Math.pow(0.71, 1.0 / 3.0);

	/** Laminar recovery factor: Pr^(1/2) with Pr ≈ 0.71 for air (White, "Viscous Fluid Flow", compressible laminar BL). */
	private static final double LAMINAR_RECOVERY_FACTOR = Math.sqrt(0.71);

	/**
	 * Nozzle-exit / base area ratio assumed when the nozzle size is unknown:
	 * typical HPR motors have A_e/A_b ~ 0.3, which the Brazzel &amp; Henderson
	 * (AGARD CP-10, 1966) style correlation in {@link #powerOnBaseDragFactor}
	 * maps to a retained base drag fraction of 0.4.
	 */
	static final double DEFAULT_NOZZLE_AREA_RATIO = 0.3;

	/**
	 * Crossflow drag coefficient for flat-plate fins at high angle of attack.
	 * From BasicTumbleStepper / techdoc.pdf, validated empirically.
	 */
	private static final double CROSSFLOW_FIN_CD = 1.42;

	/**
	 * Fin efficiency factors for crossflow drag, indexed by fin count.
	 * Accounts for fin-fin shadowing when multiple fins are present.
	 * From BasicTumbleStepper / techdoc.pdf.
	 */
	private static final double[] FIN_CROSSFLOW_EFF = { 0.0, 0.5, 1.0, 1.41, 1.81, 1.73, 1.90, 1.85 };

	/** Cap on the crossflow Cm rescale factor. */
	private static final double CROSSFLOW_CM_MAX_SCALE = 20.0;
	/** |CN| below which the crossflow Cm is faded out (CP ill-defined). */
	private static final double CROSSFLOW_CM_CN_LOW = 0.25;
	/** |CN| above which the crossflow Cm is fully rescaled. */
	private static final double CROSSFLOW_CM_CN_HIGH = 0.75;

	static {
		PolyInterpolator interpolator;
		interpolator = new PolyInterpolator(
				new double[] { 0, 17 * Math.PI / 180 },
				new double[] { 0, 17 * Math.PI / 180 });
		axialDragPoly1 = interpolator.interpolator(1, 1.3, 0, 0);

		interpolator = new PolyInterpolator(
				new double[] { 17 * Math.PI / 180, Math.PI / 2 },
				new double[] { 17 * Math.PI / 180, Math.PI / 2 },
				new double[] { Math.PI / 2 });
		axialDragPoly2 = interpolator.interpolator(1.3, 0, 0, 0, 0);

		// C1-continuous base drag blend through the transonic region.
		// Hart RM L52E06 re-anchor (2026-04-17): widened the polynomial plateau on
		// the supersonic side using Hart NACA RM L52E06 free-flight finless
		// ConfigA data (paper/data/csv/naca_rm_l52e06_base_drag.csv) as the
		// primary anchor.  BASE_BLEND_HIGH moved 1.30 → 1.50 so the polynomial
		// holds CDB ≈ 0.230 at M=1.30 (Hart reads 0.250 ± 0.013) before joining
		// the Devan-Ashwood asymptote where that correlation is actually
		// validated (M > 2.7 on TN 3393; the M=1.30 extrapolation was 44% below
		// Hart).  The M=1.30 anchor value 0.230 is just below the Hart reading
		// of 0.250 (within Hart's ±0.013 digitization uncertainty), chosen to
		// keep the peak inside 0.25-0.26 and avoid regressing TN 3393 turbulent
		// agreement.
		//
		// Matches value and derivative of the subsonic model (0.12 + 0.13*M^2)
		// at BASE_BLEND_LOW (unchanged: the re-anchor did not revise the subsonic
		// model) and
		// value and derivative of the Devan-Ashwood supersonic model
		// (A + B/M^2) at BASE_BLEND_HIGH (1.50).  Peak BASE_CD_PEAK = 0.25 at
		// M = BASE_PEAK_MACH = 1.05 is within Hart ±0.01 scatter.
		// Degree-5 polynomial: 4 value constraints + 2 derivative constraints.
		baseDragTransonicPoly = buildBaseDragTransonicPoly(BASE_DRAG_A, true);
	}

	/**
	 * Transonic base drag polynomial for a given Devan-Ashwood intercept A, so the
	 * blend stays C1 with whatever supersonic asymptote is in use.
	 */
	private static double[] buildBaseDragTransonicPoly(double devanAshwoodA, boolean exponential) {
		double supValue = supersonicBaseCD(BASE_BLEND_HIGH, devanAshwoodA, exponential);
		double supDeriv = (supersonicBaseCD(BASE_BLEND_HIGH + 1e-5, devanAshwoodA, exponential) - supValue) / 1e-5;
		PolyInterpolator baseDragInterp = new PolyInterpolator(
				new double[] { BASE_BLEND_LOW, BASE_PEAK_MACH, BASE_BLEND_MID, BASE_BLEND_HIGH },
				new double[] { BASE_BLEND_LOW, BASE_BLEND_HIGH });
		return baseDragInterp.interpolator(
				0.12 + 0.13 * BASE_BLEND_LOW * BASE_BLEND_LOW,   // subsonic value at M=0.85
				BASE_CD_PEAK,                                      // peak value at M=1.05
				BASE_CD_AT_MID,                                    // Hart-anchored value at M=1.30
				supValue,                                          // Devan-Ashwood at M=1.50
				0.26 * BASE_BLEND_LOW,                             // subsonic derivative at M=0.85
				supDeriv);                                         // Devan-Ashwood derivative at M=1.50
	}

	/**
	 * Turbulent base drag coefficient of a cylindrical body at M >= BASE_BLEND_HIGH, on the base area.
	 *
	 * @param a           base-drag intercept knob; with the exponential law its excess over the
	 *                    nominal value is added
	 * @param exponential {@link AblationConfig#exponentialBasePressure}
	 */
	private static double supersonicBaseCD(double m, double a, boolean exponential) {
		if (exponential) {
			return (1 - Math.exp(-BASE_PRESSURE_DECAY * (m - BASE_PRESSURE_MACH))) / (0.7 * m * m) + (a - BASE_DRAG_A);
		}
		return a + BASE_DRAG_B / (m * m);
	}

	/** Polynomial for a non-nominal Devan-Ashwood A (sensitivity sweeps), keyed by that A. */
	private static volatile OverridePoly overridePoly = null;

	private static final class OverridePoly {
		final double a;
		final boolean exponential;
		final double[] poly;

		OverridePoly(double a, boolean exponential) {
			this.a = a;
			this.exponential = exponential;
			this.poly = buildBaseDragTransonicPoly(a, exponential);
		}
	}

	private static double[] baseDragTransonicPoly(double devanAshwoodA) {
		boolean exponential = AblationConfig.exponentialBasePressure;
		if (devanAshwoodA == BASE_DRAG_A && exponential) {
			return baseDragTransonicPoly;
		}
		OverridePoly p = overridePoly;
		if (p == null || p.a != devanAshwoodA || p.exponential != exponential) {
			p = new OverridePoly(devanAshwoodA, exponential);
			overridePoly = p;
		}
		return p.poly;
	}

	@Override
	public DragCalculator newInstance() {
		return new BarrowmanDragCalculator();
	}

	@Override
	public void calculateDrag(FlightConfiguration configuration,
			FlightConditions conditions,
			Map<RocketComponent, AerodynamicForces> componentForces,
			Map<RocketComponent, AerodynamicForces> assemblyForces,
			AerodynamicForces totalForces,
			WarningSet warnings) {
		ensureCalcMap(configuration);
		WarningSet actualWarnings = (warnings != null) ? warnings : ignoreWarningSet;

		// Initialize per-component drag fields to 0 so components that don't
		// contribute to a given term (e.g. a nose cone has no base drag because
		// its aft radius matches the next body tube) don't leave the field at
		// its default NaN. Without this, getForceAnalysis()'s sanitize loop
		// spuriously fires "Non-finite aero coefficients" warnings for every
		// component that doesn't happen to receive a write from the loops below.
		if (componentForces != null) {
			for (AerodynamicForces f : componentForces.values()) {
				if (!Double.isFinite(f.getFrictionCD())) f.setFrictionCD(0);
				if (!Double.isFinite(f.getPressureCD())) f.setPressureCD(0);
				if (!Double.isFinite(f.getBaseCD())) f.setBaseCD(0);
				if (!Double.isFinite(f.getOverrideCD())) f.setOverrideCD(0);
			}
		}

		// Component-scale knobs (AblationConfig): exactly 1.0 in production. The per-component
		// breakdown in componentForces is left unscaled for friction and base.
		double frictionCD = calculateFrictionCD(configuration, conditions, componentForces, actualWarnings)
				* AblationConfig.frictionCdScale;
		double pressureCD = calculatePressureCD(configuration, conditions, componentForces, actualWarnings);
		double baseCD = calculateBaseCD(configuration, conditions, componentForces, actualWarnings)
				* AblationConfig.baseCdScale;
		double overrideCD = calculateOverrideCD(configuration, componentForces, assemblyForces);

		totalForces.setFrictionCD(frictionCD);
		totalForces.setPressureCD(pressureCD);
		totalForces.setBaseCD(baseCD);
		totalForces.setOverrideCD(overrideCD);

		// No lift-induced term is added here. The stepper applies CDaxial along the
		// body axis and CN normal to it, so the wind-axis drag already contains the
		// CN*sin(alpha) projection; adding it to CD as well counted it twice.
		// Total-Cd scale: model-sensitivity knob (AblationConfig); identity in production,
		// any other value raises Warning.ABLATION_ACTIVE.
		double rawTotalCD = frictionCD + pressureCD + baseCD + overrideCD;
		totalForces.setCD(rawTotalCD * AblationConfig.cdScale);
		totalForces.setCDaxial(calculateAxialCD(conditions, totalForces.getCD()));

		// Crossflow drag at high AoA: when the rocket is tumbling or at large
		// angle of attack, the side profile acts as a bluff body. The Barrowman
		// stability calculator underestimates the normal force at post-stall
		// angles (fin CN capped at 20°, body CN linearized). This adds the
		// crossflow drag as a normal force so the RK4 stepper properly
		// decelerates the rocket through force resolution.
		double crossflowCN = computeCrossflowCN(configuration, conditions);
		double existingCN = totalForces.getCN();
		if (crossflowCN > Math.abs(existingCN)) {
			double newCN = existingCN >= 0 ? crossflowCN : -crossflowCN;
			// Scale Cm proportionally so the effective CP stays at the same
			// location.  Without this, replacing a small Barrowman CN with a
			// large crossflow CN while keeping the old Cm creates an artificial
			// destabilizing moment (Cm_CG = Cm - CN*xCG/refLen) that drives
			// rotational divergence.
			// When existingCN is too small, CP is ill-defined, so the moment is
			// faded out instead (crossflow drag at extreme AoA acts roughly through
			// the planform centroid, near the CG for typical rockets). The two
			// regimes are blended by |CN| so Cm has no step: the factor is 1 where
			// the crossflow first takes over (scale = 1) and tends to the scaled
			// moment for large |CN| and to zero for small |CN|.
			totalForces.setCm(totalForces.getCm() * crossflowCmFactor(existingCN, newCN));
			totalForces.setCN(newCN);
		}
	}

	/**
	 * Factor on Cm when the crossflow normal force replaces the Barrowman CN.
	 * With s = |newCN/existingCN| (capped) and w a smoothstep in |existingCN|
	 * from 0.25 to 0.75, the factor is w*s + (1-w)/s: the moment keeps the CP
	 * fixed when the CP is well defined, fades out when it is not, and equals 1
	 * where the crossflow first takes over (s = 1), so Cm has no step.
	 *
	 * @param existingCN Barrowman normal force coefficient
	 * @param newCN      crossflow normal force coefficient replacing it
	 * @return multiplier on Cm
	 */
	static double crossflowCmFactor(double existingCN, double newCN) {
		double scale = Math.abs(existingCN) > 1e-12
				? Math.min(Math.abs(newCN / existingCN), CROSSFLOW_CM_MAX_SCALE)
				: CROSSFLOW_CM_MAX_SCALE;
		double w = smoothstep((Math.abs(existingCN) - CROSSFLOW_CM_CN_LOW)
				/ (CROSSFLOW_CM_CN_HIGH - CROSSFLOW_CM_CN_LOW));
		return w * scale + (1.0 - w) / scale;
	}

	@Override
	public double toAxialDrag(FlightConditions conditions, double cd) {
		return calculateAxialCD(conditions, cd);
	}

	@Override
	public void voidAerodynamicCache() {
		calcMap = null;
		geometryCache = null;
	}

	/**
	 * Friction drag coefficient of one instance of each component from the latest
	 * {@link #calculateFrictionCD} (form factor and transition factor included), and the pressure
	 * drag of one instance of each protuberance from {@link #calculatePressureCD}: the viscous
	 * forebody drag that sets the base drag ({@link #forebodyViscousDragCoefficient}).
	 */
	private final Map<RocketComponent, Double> componentFriction = new IdentityHashMap<>();
	private final Map<RocketComponent, Double> protuberancePressure = new IdentityHashMap<>();

	private double calculateFrictionCD(FlightConfiguration configuration, FlightConditions conditions,
			Map<RocketComponent, AerodynamicForces> forceMap, WarningSet warningSet) {
		componentFriction.clear();
		double mach = conditions.getMach();
		double Re = calculateReynoldsNumber(configuration, conditions);
		double T_e = conditions.getAtmosphericConditions().getTemperature();
		double T_w = conditions.getWallTemperature();
		double Cf = calculateFrictionCoefficient(configuration, mach, Re, T_e, T_w,
				conditions.isForceTurbulentBL());
		double roughnessCorrection = calculateRoughnessCorrection(mach, T_e, T_w);

		ensureCalcMap(configuration);
		GeometryCache geom = geometry(configuration);

		double otherFrictionCD = 0;
		double bodyFrictionCD = 0;

		double[] roughnessLimited = new double[Finish.values().length];
		Arrays.fill(roughnessLimited, Double.NaN);

		InstanceMap imap = configuration.getActiveInstances();
		for (Map.Entry<RocketComponent, ArrayList<InstanceContext>> entry : imap.entrySet()) {
			RocketComponent c = entry.getKey();

			if (!c.isAerodynamic()) {
				continue;
			}

			if (c.isCDOverridden() || c.isCDOverriddenByAncestor()) {
				continue;
			}

			Finish finish = ((ExternalComponent) c).getFinish();
			if (Double.isNaN(roughnessLimited[finish.ordinal()])) {
				roughnessLimited[finish.ordinal()] = 0.032
						* Math.pow(finish.getRoughnessSize() / configuration.getLengthAerodynamic(), 0.2)
						* roughnessCorrection;
			}

			RocketComponentCalc calc = calcMap.get(c);
			double componentCf;
			double ownLength = AblationConfig.finFrictionAtMacReynolds
					? calc.getFrictionReferenceLength() : Double.NaN;
			if (ownLength > MathUtil.EPSILON && Re > 0) {
				// Component build-up (Raymer Sec. 12.5.3; DATCOM 4.1.5.1): a fin's boundary layer
				// restarts at its leading edge, so its Cf, and its roughness cut-off, belong to its
				// own chord. Same transition and roughness logic as the body, at that length.
				double ownRe = Re * ownLength / configuration.getLengthAerodynamic();
				double ownCf = calculateFrictionCoefficient(configuration, mach, ownRe, T_e, T_w,
						conditions.isForceTurbulentBL());
				componentCf = configuration.getRocket().isPerfectFinish() ? ownCf
						: Math.max(ownCf, 0.032 * Math.pow(finish.getRoughnessSize() / ownLength, 0.2)
								* roughnessCorrection);
			} else if (configuration.getRocket().isPerfectFinish()) {
				// "Perfect finish" is reserved for unusually smooth, carefully-prepared
				// airframes that can sustain natural transition. In that regime the mixed
				// laminar/turbulent smooth-plate Cf from calculateFrictionCoefficient()
				// already captures the dominant physics. Applying the old fully-rough
				// turbulent floor here overwhelms the laminar benefit and over-predicts
				// drag on polished calibration models such as AGARD-B.
				componentCf = Cf;
			} else {
				componentCf = Math.max(Cf, roughnessLimited[finish.ordinal()]);
			}

			double componentFrictionCD = calc.calculateFrictionCD(conditions, componentCf, warningSet);
			int instanceCount = entry.getValue().size();

			if (c instanceof SymmetricComponent) {
				bodyFrictionCD += instanceCount * componentFrictionCD;
			} else {
				otherFrictionCD += instanceCount * componentFrictionCD;
			}
			componentFriction.put(c, componentFrictionCD);

			AerodynamicForces f = forceMap != null ? forceMap.get(c) : null;
			if (f != null) {
				f.setFrictionCD(componentFrictionCD);
			}
		}

		// Hoerner streamlined body form factor for bodies of revolution.
		// Reference: Hoerner "Fluid Dynamic Drag" (1965), Ch. 6 Eq. 6-21
		// FF = 1 + 1.5/(L/d)^1.5 + 7/(L/d)^3
		// This accounts for pressure gradient effects on the boundary layer
		// that increase friction drag beyond flat-plate values.
		// Note: Hoerner also has a non-streamlined formula (1 + 60/f^3 + 0.0025*f)
		// which gives higher corrections; the streamlined formula is more
		// appropriate for the rocket geometries we're modeling.
		double totalLength = geom.frictionLength;
		double ld = totalLength / (2.0 * geom.frictionMaxR); // fineness ratio L/d
		double correction = 1.0 + 1.5 / Math.pow(ld, 1.5) + 7.0 / Math.pow(ld, 3.0);

		// Phase 8c: Boundary layer transition correction.
		//
		// Perfect-finish rockets now account for transition inside
		// calculateFrictionCoefficient() using a mixed laminar/turbulent smooth-plate
		// average Cf, so applying the old heuristic factor here would double-count the
		// laminar reduction. Keep the pragmatic HPR cap-and-factor only for ordinary
		// rockets, where surface discontinuities trip transition almost immediately.
		//
		// Note: RASAero Turbulence=True is applied inside
		// calculateFrictionCoefficient() only for the perfect-finish laminar branch.
		// Ordinary painted HPR imports already use the fully-turbulent rough-plate
		// branch, so the flag remains a no-op there and protects the SimVReal
		// corpus from a spurious blanket drag increase.
		double transitionFactor = 1.0;
		if (!configuration.getRocket().isPerfectFinish() && AblationConfig.laminarRunHaircut) {
			double velocity = conditions.getVelocity();
			double kinematicViscosity = conditions.getAtmosphericConditions().getKinematicViscosity();
			double fLam = laminarFraction(mach, totalLength, velocity, kinematicViscosity);
			// Real painted HPR airframes (paint, couplers, fin fillets, launch lugs) trip
			// the boundary layer within inches. Only "perfect finish" rockets can sustain
			// extended laminar flow; otherwise cap the laminar fraction to a small value.
			// Without this cap the Michel-criterion Re_tr = 3e6 produces ~17% friction
			// haircut on typical HPR airframes at low Mach — a systematic subsonic drag
			// deficit visible in the SimVReal benchmark overshoot cluster.
			fLam = Math.min(fLam, 0.05);
			transitionFactor = 1.0 - AblationConfig.laminarHaircutCoefficient * fLam;
		}

		if (forceMap != null) {
			for (Map.Entry<RocketComponent, AerodynamicForces> entry : forceMap.entrySet()) {
				if (entry.getKey() instanceof SymmetricComponent) {
					entry.getValue().setFrictionCD(entry.getValue().getFrictionCD() * correction * transitionFactor);
				} else {
					entry.getValue().setFrictionCD(entry.getValue().getFrictionCD() * transitionFactor);
				}
			}
		}
		for (Map.Entry<RocketComponent, Double> entry : componentFriction.entrySet()) {
			double factor = entry.getKey() instanceof SymmetricComponent ? correction * transitionFactor : transitionFactor;
			entry.setValue(entry.getValue() * factor);
		}

		return (otherFrictionCD + correction * bodyFrictionCD) * transitionFactor;
	}

	private double calculateReynoldsNumber(FlightConfiguration configuration, FlightConditions conditions) {
		return conditions.getVelocity() * configuration.getLengthAerodynamic() /
				conditions.getAtmosphericConditions().getKinematicViscosity();
	}

	/**
	 * Calculate the compressible skin friction coefficient, averaged over the
	 * body length (it multiplies the wetted area).
	 * <p>
	 * Subsonic (M &lt;= 0.9): the incompressible Cf with the empirical Mach
	 * correction of the original OpenRocket model.
	 * <p>
	 * Supersonic (M &gt;= 1.1): the Van Driest II transformation of the
	 * Karman-Schoenherr average Cf (Hopkins, NASA TN D-6945). For perfect-finish
	 * rockets the laminar run ahead of transition is kept and transformed with
	 * the Eckert reference temperature (Chapman-Rubesin), so the laminar benefit
	 * carries through Mach 1 instead of vanishing.
	 * <p>
	 * Transonic (M 0.9–1.1): C1 (smoothstep) blend of the two.
	 *
	 * @param configuration    rocket configuration (for finish type)
	 * @param mach             freestream Mach number
	 * @param Re               freestream Reynolds number
	 * @param T_e              freestream static temperature (K)
	 * @param T_w              outer-skin temperature (K), NaN for an adiabatic wall
	 * @param forceTurbulentBL when {@code true} the boundary layer is forced to
	 *                         fully-turbulent from x=0 regardless of surface
	 *                         finish or transition Reynolds number. Mirrors the
	 *                         RASAero II {@code Turbulence=True} CDX1 flag.
	 * @return skin friction coefficient referenced to freestream dynamic pressure
	 */
	private double calculateFrictionCoefficient(FlightConfiguration configuration, double mach, double Re, double T_e,
			boolean forceTurbulentBL) {
		return calculateFrictionCoefficient(configuration, mach, Re, T_e, Double.NaN, forceTurbulentBL);
	}

	/** {@link #calculateFrictionCoefficient(FlightConfiguration, double, double, double, boolean)} on a wall at T_w. */
	private double calculateFrictionCoefficient(FlightConfiguration configuration, double mach, double Re, double T_e,
			double T_w, boolean forceTurbulentBL) {
		boolean perfectFinish = configuration.getRocket().isPerfectFinish() && !forceTurbulentBL;
		return frictionCoefficient(perfectFinish, mach, Re, T_e, T_w);
	}

	/**
	 * Length-averaged skin friction coefficient; see
	 * {@link #calculateFrictionCoefficient}.
	 *
	 * @param perfectFinish true for a smooth surface with natural transition
	 * @param mach          freestream Mach number
	 * @param Re            length Reynolds number
	 * @param T_e           freestream static temperature (K)
	 * @return average skin friction coefficient
	 */
	static double frictionCoefficient(boolean perfectFinish, double mach, double Re, double T_e) {
		return frictionCoefficient(perfectFinish, mach, Re, T_e, Double.NaN);
	}

	/**
	 * Length-averaged skin friction coefficient on a wall at temperature {@code T_w}; see
	 * {@link #calculateFrictionCoefficient}. The wall temperature enters only the compressible
	 * (supersonic) branch: the subsonic branch is upstream OpenRocket's empirical correlation.
	 *
	 * @param perfectFinish true for a smooth surface with natural transition
	 * @param mach          freestream Mach number
	 * @param Re            length Reynolds number
	 * @param T_e           freestream static temperature (K)
	 * @param T_w           wall temperature (K), NaN for an adiabatic wall
	 * @return average skin friction coefficient
	 */
	static double frictionCoefficient(boolean perfectFinish, double mach, double Re, double T_e, double T_w) {
		double reTransition = transitionReynoldsNumber(mach);
		double CfBase = perfectFinish
				? smoothFinishTransitionCf(Re, reTransition)
				: incompressibleCf(Re, false);
		double CfSubsonic = CfBase * subsonicCfCorrection(mach, Re, perfectFinish);

		// Model-sensitivity knob (AblationConfig); off in production, and setting it raises
		// Warning.ABLATION_ACTIVE. It disables Van Driest II by extending the subsonic
		// incompressible+correction branch across all Mach.
		if (AblationConfig.disableVanDriestII) {
			return CfSubsonic;
		}

		double w = compressibleBlendWeight(mach);
		if (w <= 0.0) {
			return CfSubsonic;
		}

		// Van Driest II compressible transformation (NASA TN D-6945, Hopkins 1972).
		// Hopkins & Inouye (1971 AIAA J.) showed Van Driest II gives the best
		// agreement with experimental data across M 1.5-9.
		double CfSupersonic = perfectFinish
				? compressibleTransitionCf(mach, Re, T_e, T_w, reTransition)
				: vanDriestIICf(mach, Re, T_e, T_w);

		return CfSubsonic + w * (CfSupersonic - CfSubsonic);
	}

	/**
	 * Weight of the compressible (supersonic) friction model: 0 up to M 0.9,
	 * 1 from M 1.1, Hermite smoothstep in between so Cf(M) is C1.
	 */
	static double compressibleBlendWeight(double mach) {
		return smoothstep((mach - CF_BLEND_LOW) / (CF_BLEND_HIGH - CF_BLEND_LOW));
	}

	/**
	 * Compressible average Cf for a smooth plate with natural transition at
	 * {@code reTransition}.
	 * <p>
	 * Same composition as {@link #smoothFinishTransitionCf}: the turbulent average
	 * over the full length minus the turbulent average over the laminar run, plus
	 * the laminar average over that run (Prandtl-Schlichting mixed-flow plate,
	 * Schlichting "Boundary-Layer Theory"). Turbulent parts use Van Driest II
	 * (NASA TN D-6945); the laminar part uses the Eckert reference temperature,
	 * i.e. the Chapman-Rubesin factor (White, "Viscous Fluid Flow").
	 */
	static double compressibleTransitionCf(double mach, double Re, double T_e, double reTransition) {
		return compressibleTransitionCf(mach, Re, T_e, Double.NaN, reTransition);
	}

	/** {@link #compressibleTransitionCf(double, double, double, double)} on a wall at {@code T_w} (NaN: adiabatic). */
	static double compressibleTransitionCf(double mach, double Re, double T_e, double T_w, double reTransition) {
		if (reTransition <= 1.0e4 || Re <= reTransition) {
			return compressibleLaminarCf(mach, Re, T_e, T_w);
		}
		double cfTurb = vanDriestIICf(mach, Re, T_e, T_w);
		double cfTurbLam = vanDriestIICf(mach, reTransition, T_e, T_w);
		double cfLam = compressibleLaminarCf(mach, reTransition, T_e, T_w);
		double cf = cfTurb - (reTransition / Re) * (cfTurbLam - cfLam);
		return Math.max(cf, 1.0e-6);
	}

	/**
	 * Compressible Blasius average Cf = 1.328/sqrt(Re*) * T_e/T*, with Re* and
	 * T* from the Eckert reference temperature for a laminar adiabatic wall
	 * (Eckert 1955; White, "Viscous Fluid Flow").
	 */
	static double compressibleLaminarCf(double mach, double Re, double T_e) {
		return compressibleLaminarCf(mach, Re, T_e, Double.NaN);
	}

	/**
	 * {@link #compressibleLaminarCf(double, double, double)} on a wall at {@code T_w}: Eckert's
	 * reference temperature T* = T_e (1 + 0.032 M^2 + 0.58 (T_w/T_e - 1)) with the given wall
	 * temperature in place of the laminar recovery temperature (NaN: adiabatic).
	 */
	static double compressibleLaminarCf(double mach, double Re, double T_e, double T_w) {
		double re = Math.max(Re, 1.0e4);
		double tStar = Double.isNaN(T_w)
				? calculateReferenceTemperature(mach, T_e, LAMINAR_RECOVERY_FACTOR)
				: T_e * (1.0 + 0.032 * mach * mach + 0.58 * (T_w / T_e - 1.0));
		double reStar = calculateEckertReynolds(re, T_e, tStar);
		return 1.328 / Math.sqrt(reStar) * (T_e / tStar);
	}

	/**
	 * Incompressible skin friction coefficient from the Reynolds number.
	 * <p>
	 * For perfect (smooth) finish: uses laminar (Blasius) below Re = 5.39e5,
	 * turbulent (Schlichting) above. For rough finish: always turbulent.
	 */
	private static double incompressibleCf(double Re, boolean perfectFinish) {
		if (perfectFinish) {
			if (Re < 1.0e4) {
				return 1.33e-2;
			} else if (Re < 5.39e5) {
				return 1.328 / MathUtil.safeSqrt(Re);
			} else {
				return 1.0 / pow2(1.50 * Math.log(Re) - 5.6) - 1700 / Re;
			}
		} else {
			if (Re < 1.0e4) {
				return 1.48e-2;
			} else {
				return 1.0 / pow2(1.50 * Math.log(Re) - 5.6);
			}
		}
	}

	/**
	 * Average incompressible skin-friction coefficient for a smooth plate with
	 * natural transition at {@code Re_transition}.
	 * <p>
	 * For {@code Re <= Re_transition}, the boundary layer stays laminar over the
	 * full length and the Blasius average applies. Above transition, use the
	 * classical mixed flat-plate relation:
	 * <pre>
	 * Cf = 0.074 / Re^0.2 - A / Re
	 * A = 0.074 * Re_tr^0.8 - 1.328 * sqrt(Re_tr)
	 * </pre>
	 * which reduces to the well-known {@code -1742/Re} correction when
	 * {@code Re_tr = 5e5}.
	 */
	static double smoothFinishTransitionCf(double Re, double reTransition) {
		if (Re < 1.0e4) {
			return 1.33e-2;
		}
		if (reTransition <= 1.0e4 || Re <= reTransition) {
			return 1.328 / MathUtil.safeSqrt(Re);
		}

		double a = 0.074 * Math.pow(reTransition, 0.8) - 1.328 * Math.sqrt(reTransition);
		double cf = 0.074 / Math.pow(Re, 0.2) - a / Re;
		return Math.max(cf, 1.0e-6);
	}

	/**
	 * Subsonic compressibility correction factor for skin friction.
	 * <p>
	 * For perfect finish, the correction ramps in for Re between 1e6 and 3e6.
	 * For rough finish, no Re dependence.
	 */
	private static double subsonicCfCorrection(double mach, double Re, boolean perfectFinish) {
		if (perfectFinish) {
			if (Re > 1.0e6) {
				if (Re < 3.0e6) {
					return 1 - 0.1 * pow2(mach) * (Re - 1.0e6) / 2.0e6;
				} else {
					return 1 - 0.1 * pow2(mach);
				}
			}
			return 1.0;
		} else {
			return 1 - 0.1 * pow2(mach);
		}
	}

	/**
	 * Compute the Eckert reference temperature T* for a turbulent adiabatic wall.
	 *
	 * @param mach freestream Mach number
	 * @param T_e  freestream static temperature (K)
	 * @return reference temperature T* (K)
	 * @see #calculateReferenceTemperature(double, double, double)
	 */
	static double calculateReferenceTemperature(double mach, double T_e) {
		return calculateReferenceTemperature(mach, T_e, TURBULENT_RECOVERY_FACTOR);
	}

	/**
	 * Compute the Eckert reference temperature T*.
	 * <p>
	 * For an adiabatic wall the wall temperature equals the recovery temperature:
	 * T_w = T_e * (1 + r * (gamma-1)/2 * M²). The reference temperature is then
	 * T* = T_e * (1 + 0.032*M² + 0.58*(T_w/T_e - 1)) (Eckert 1955).
	 *
	 * @param mach           freestream Mach number
	 * @param T_e            freestream static temperature (K)
	 * @param recoveryFactor recovery factor r (Pr^1/2 laminar, Pr^1/3 turbulent)
	 * @return reference temperature T* (K)
	 */
	static double calculateReferenceTemperature(double mach, double T_e, double recoveryFactor) {
		double M2 = mach * mach;
		double T_w = T_e * (1.0 + recoveryFactor
				* (AtmosphericConditions.GAMMA - 1.0) / 2.0 * M2);
		return T_e * (1.0 + 0.032 * M2 + 0.58 * (T_w / T_e - 1.0));
	}

	/**
	 * Compute the corrected Reynolds number at the Eckert reference temperature.
	 * <p>
	 * {@code Re_star = Re * (rho_star / rho_e) / (mu_star / mu_e)}
	 * <p>
	 * Density ratio from ideal gas at constant pressure: {@code rho_star/rho_e = T_e/T_star}.
	 * Viscosity ratio from Sutherland's law:
	 * {@code mu_star/mu_e = (T_star/T_e)^(3/2) * (T_e+S)/(T_star+S)}.
	 *
	 * @param Re     freestream Reynolds number
	 * @param T_e    freestream static temperature (K)
	 * @param T_star Eckert reference temperature (K)
	 * @return corrected Reynolds number
	 */
	static double calculateEckertReynolds(double Re, double T_e, double T_star) {
		double densityRatio = T_e / T_star;
		double tempRatio = T_star / T_e;
		double viscosityRatio = Math.pow(tempRatio, 1.5)
				* (T_e + S_SUTHERLAND) / (T_star + S_SUTHERLAND);
		return Re * densityRatio / viscosityRatio;
	}

	// ==================== Van Driest II Method ====================
	// NASA TN D-6945, Hopkins (1972), Eqs. 1-18.
	// Van Driest II transformation: maps compressible BL to incompressible
	// via Fc, Ftheta, Fx transformation functions. Recovery factor r = 0.88.

	/**
	 * Van Driest II recovery factor (TN D-6945 recommends 0.88). Read from
	 * {@code AblationConfig.vd2RecoveryOverride}, a model-sensitivity knob; the default
	 * is 0.88, and any other value raises Warning.ABLATION_ACTIVE.
	 */
	private static double vd2Recovery() {
		return AblationConfig.vd2RecoveryOverride;
	}

	/**
	 * Compressible length-averaged skin-friction coefficient via the Van Driest II
	 * transformation.
	 * <p>
	 * Reference: Hopkins, E.J., "Charts for Predicting Turbulent Skin Friction
	 * from the Van Driest Method (II)," NASA TN D-6945, October 1972.
	 * <p>
	 * The length Reynolds number is transformed to an equivalent incompressible
	 * one (Eq. 7, Re_bar = F_x Re), the Karman-Schoenherr formula (Eq. 1) gives
	 * the incompressible AVERAGE CF_bar, and Eq. 4 transforms back:
	 * CF = CF_bar / Fc. The average (not the local cf of Eq. 2) is returned
	 * because the caller multiplies it by the whole wetted area.
	 *
	 * @param mach edge Mach number (must be > 0)
	 * @param reX  length Reynolds number
	 * @param te   edge static temperature (K)
	 * @return average compressible skin-friction coefficient
	 */
	public static double vanDriestIICf(double mach, double reX, double te) {
		return vanDriestIICf(mach, reX, te, Double.NaN);
	}

	/**
	 * {@link #vanDriestIICf(double, double, double)} on a wall at temperature {@code tw}. Hopkins'
	 * transformation (TN D-6945 Eqs. 8-17) carries the wall-to-edge temperature ratio F = T_w/T_e
	 * explicitly; a wall colder than the recovery temperature has denser, less viscous air next
	 * to it and so a higher skin friction. The free-flight measurements of Sommer &amp; Short
	 * (NACA TN 3391, Table II: M 2.8-5.6, T_w/T_aw 0.3-0.45) and of Loposer &amp; Rumsey on the
	 * NACA RM-10 (RM L54G14, M 1-3.7, skin heating and cooling) follow this prediction, not the
	 * adiabatic-wall value.
	 *
	 * @param mach edge Mach number
	 * @param reX  length Reynolds number
	 * @param te   edge static temperature (K)
	 * @param tw   wall temperature (K), NaN for the adiabatic wall
	 * @return average compressible skin-friction coefficient
	 */
	public static double vanDriestIICf(double mach, double reX, double te, double tw) {
		if (mach < 0.01 || reX < 1e3) {
			// At very low Mach, VD-II degenerates; use incompressible directly
			return incompressibleCf(reX, false);
		}

		// Adiabatic wall temperature: Tw = Te * (1 + r*(gamma-1)/2 * M^2), unless the wall
		// temperature is given
		if (Double.isNaN(tw) || !(tw > 0)) {
			tw = te * (1.0 + vd2Recovery() * 0.2 * mach * mach);
		}

		// Transformation function Fc (Eqs. 8, 12-17)
		double Fc = computeVD2Fc(mach, tw / te);

		// Transformation function Ftheta (Eq. 10) using Sutherland viscosity
		double Ftheta = computeVD2Ftheta(te, tw);

		// Fx = Ftheta / Fc (Eq. 11)
		double Fx = Ftheta / Fc;

		// Transform to incompressible Re: Re_bar_x = Fx * Re_x (Eq. 7)
		double reBarX = Fx * reX;
		if (reBarX < 1e3) reBarX = 1e3;

		// Solve Karman-Schoenherr for the incompressible average CF (Eq. 1)
		double cfBarAvg = solveSchoenherrCF(reBarX);

		// Transform back to compressible: CF = CF_bar / Fc (Eq. 4)
		return cfBarAvg / Fc;
	}

	/**
	 * Van Driest II skin-friction transformation function Fc (Eq. 8).
	 * Fc = r*m / (arcsin(alpha) + arcsin(beta))^2
	 */
	private static double computeVD2Fc(double mach, double twTe) {
		double m = 0.2 * mach * mach;  // Eq. (17)
		double F = twTe;                // Eq. (16)
		double r = vd2Recovery();
		double A = Math.sqrt(r * m / F); // Eq. (14)
		double B = (1.0 + r * m - F) / F; // Eq. (15)

		double disc = Math.sqrt(4.0 * A * A + B * B);
		double alpha = (2.0 * A * A - B) / disc; // Eq. (12)
		double beta = B / disc;                    // Eq. (13)

		// Clamp to [-1, 1] for arcsin safety
		alpha = Math.max(-1.0, Math.min(1.0, alpha));
		beta = Math.max(-1.0, Math.min(1.0, beta));

		double denom = Math.asin(alpha) + Math.asin(beta);
		if (Math.abs(denom) < 1e-10) {
			// Degenerate case (M → 0): Fc → 1
			return 1.0;
		}
		return vd2Recovery() * m / (denom * denom);
	}

	/**
	 * Van Driest II Reynolds-number transformation F_Rtheta = mu_e / mu_w
	 * (TN D-6945 Eq. 10), with the viscosity ratio from Sutherland's law. The
	 * Keyes form of Eq. 10 is an alternative viscosity law, not an extra factor,
	 * so it is not applied on top of Sutherland.
	 */
	private static double computeVD2Ftheta(double te, double tw) {
		return Math.pow(te / tw, 1.5) * (tw + S_SUTHERLAND) / (te + S_SUTHERLAND);
	}

	/**
	 * Solve the Schoenherr (Karman-Schoenherr) implicit formula for average Cf.
	 * Eq. (1): 0.242 / sqrt(CF) = log10(Re_x * CF)
	 * Uses Newton-Raphson iteration.
	 */
	private static double solveSchoenherrCF(double reX) {
		// Initial guess from Schultz-Grunow approximation
		double cf = 0.455 / Math.pow(Math.log10(reX), 2.58);
		for (int i = 0; i < 50; i++) {
			double sqrtCf = Math.sqrt(cf);
			double lhs = 0.242 / sqrtCf;
			double rhs = Math.log10(reX * cf);
			double residual = lhs - rhs;
			double dRes = -0.121 / (cf * sqrtCf) - 1.0 / (cf * Math.log(10));
			double delta = residual / dRes;
			cf -= delta;
			if (cf < 1e-8) cf = 1e-8;
			if (Math.abs(delta) < 1e-12) break;
		}
		return cf;
	}

	/**
	 * Compressibility factor for the fully-rough (sand-grain) skin friction floor.
	 * <p>
	 * Subsonic: the original OpenRocket 1 - 0.1 M². Supersonic: fully-rough Cf
	 * scales with the wall-to-edge density ratio, Cf/Cf_inc = T_e/T_aw =
	 * 1/(1 + r (gamma-1)/2 M²) (Goddard, J. Aero. Sci. 26(1), 1959), with the same
	 * recovery factor as Van Driest II. Blended with the same C1 weight as the
	 * smooth-wall Cf so rough and smooth finishes switch regime together.
	 */
	static double calculateRoughnessCorrection(double mach) {
		return calculateRoughnessCorrection(mach, Double.NaN, Double.NaN);
	}

	/**
	 * {@link #calculateRoughnessCorrection(double)} on a wall at temperature {@code T_w}: Goddard's
	 * density ratio is T_e/T_w (NaN wall temperature: the adiabatic T_e/T_aw).
	 *
	 * @param mach freestream Mach number
	 * @param T_e  freestream static temperature (K)
	 * @param T_w  wall temperature (K), or NaN for the adiabatic wall
	 * @return compressibility factor of the fully-rough skin friction
	 */
	static double calculateRoughnessCorrection(double mach, double T_e, double T_w) {
		double subsonic = 1 - 0.1 * pow2(mach);
		double w = compressibleBlendWeight(mach);
		if (w <= 0.0) {
			return subsonic;
		}
		double supersonic = Double.isNaN(T_w) || !(T_w > 0) || !(T_e > 0)
				? 1.0 / (1.0 + vd2Recovery() * 0.2 * pow2(mach))
				: T_e / T_w;
		return subsonic + w * (supersonic - subsonic);
	}

	private double calculatePressureCD(FlightConfiguration configuration, FlightConditions conditions,
			Map<RocketComponent, AerodynamicForces> forceMap, WarningSet warningSet) {
		ensureCalcMap(configuration);
		GeometryCache geom = geometry(configuration);
		protuberancePressure.clear();

		// Forward-facing step drag uses the stagnation pressure coefficient: the
		// isentropic value subsonically and a fit to the Rayleigh pitot Cp_max
		// supersonically, with Hoerner's 0.85 disk factor (see calculateStagnationCD).
		double stagnation = calculateStagnationCD(conditions.getMach());
		// The base Cd charged to boattails, aft-facing steps and tube interstices is bounded
		// like that of the true bases (calculateBaseCD below)
		double base = Math.min(calculateBaseCD(conditions.getMach()), vacuumBaseCD(conditions.getMach()));

		double total = 0;
		InstanceMap imap = configuration.getActiveInstances();
		for (Map.Entry<RocketComponent, ArrayList<InstanceContext>> entry : imap.entrySet()) {
			RocketComponent c = entry.getKey();

			if (!c.isAerodynamic()) {
				continue;
			}

			if (c.isCDOverridden() || c.isCDOverriddenByAncestor()) {
				continue;
			}

			int instanceCount = entry.getValue().size();

			RocketComponentCalc calc = calcMap.get(c);
			Double run = geom.boundaryLayerRuns.get(c);
			double cd = (calc instanceof SymmetricComponentCalc symmetric && run != null)
					? symmetric.calculatePressureCD(conditions, stagnation, base, warningSet, run)
					: calc.calculatePressureCD(conditions, stagnation, base, warningSet);
			// Component-scale knobs (AblationConfig): exactly 1.0 in production.
			cd *= c instanceof FinSet ? AblationConfig.finPressureCdScale : AblationConfig.bodyPressureCdScale;

			AerodynamicForces f = forceMap != null ? forceMap.get(c) : null;
			if (f != null) {
				f.setPressureCD(cd);
			}
			if (c instanceof RailButton || c instanceof LaunchLug) {
				protuberancePressure.put(c, cd);
			}

			total += cd * instanceCount;

			StepFace step = geom.steps.get(c);
			if (step != null) {
				// The step face sits in the boundary layer of the body ahead of it, so it
				// sees the stagnation pressure of the boundary-layer flow over its height.
				double faceCd = immersedFaceCD((m, t) -> calculateStagnationCD(m), step.innerRadius(),
						step.outerRadius(), step.run(), conditions.getMach(),
						conditions.getAtmosphericConditions().getTemperature(), conditions);
				double diskCd = faceCd * step.area() / conditions.getRefArea();
				total += instanceCount * diskCd;
				if (f != null) {
					f.setPressureCD(f.getPressureCD() + diskCd);
				}
			}
		}

		// Fix C: slender-body supersonic pressure drag. Classical smooth-cylinder
		// Cdp=0 underestimates long-L/D bodies at M>1; add a body-scale
		// pressure-drag contribution driven by BL-displacement + surface shocklets.
		double slenderCdp = AblationConfig.slenderBodyPressureDrag
				? slenderBodyPressureCD(geom.coreBodyTubeLength, conditions) : 0.0;
		if (slenderCdp > 0.0) {
			total += slenderCdp;
			// Per-component breakdown only: share over the core-stack cylinders by length.
			if (forceMap != null) {
				for (Map.Entry<RocketComponent, Double> share : geom.slenderShares.entrySet()) {
					AerodynamicForces f = forceMap.get(share.getKey());
					if (f != null) {
						f.setPressureCD(f.getPressureCD() + slenderCdp * share.getValue());
					}
				}
			}
		}

		return total;
	}

	/**
	 * Find the largest fore radius of any active, coaxial SymmetricComponent whose
	 * fore face abuts the aft face of {@code s}. Used to patch up base-drag
	 * accounting for fin cans or boat-tails hosted in coaxial PodSets that
	 * {@link SymmetricComponent#getNextSymmetricComponent()} does not detect.
	 *
	 * <p>Handles the <b>abutting topology</b> (e.g. Qu8k, IonDrive) where the
	 * downstream component's fore face sits exactly at {@code s}'s aft face.
	 *
	 * <p>Note: the <b>sleeve topology</b> (e.g. DontDebate fin can) where a larger-OD
	 * component overlaps the aft section of {@code s} is intentionally deferred until
	 * fin-can step drag is also modelled, to avoid a net drag-accounting regression
	 * from fixing only the base-drag double-count.
	 *
	 * @return the abutting fore radius, or 0 if nothing abuts.
	 */
	private static double findAbuttingDownstreamRadius(SymmetricComponent s,
			ArrayList<InstanceContext> sContexts, InstanceMap imap,
			FlightConfiguration configuration) {
		if (sContexts == null || sContexts.isEmpty()) return 0;

		// Use the first instance of s to locate its aft face.
		InstanceContext sCtx = sContexts.get(0);
		CoordinateIF sLoc = sCtx.getLocation();
		double sAftX = sLoc.getX() + s.getLength();
		double sY = sLoc.getY();
		double sZ = sLoc.getZ();

		final double X_TOL = 1.0e-4;      // 0.1 mm abutment tolerance

		double bestRadius = 0;
		for (Map.Entry<RocketComponent, ArrayList<InstanceContext>> e2 : imap.entrySet()) {
			RocketComponent c2 = e2.getKey();
			if (c2 == s || !(c2 instanceof SymmetricComponent)) continue;
			if (!configuration.isComponentActive(c2)) continue;

			SymmetricComponent other = (SymmetricComponent) c2;
			for (InstanceContext ctx : e2.getValue()) {
				CoordinateIF loc = ctx.getLocation();
				// Coaxial with s?
				if (Math.abs(loc.getY() - sY) > AXIS_TOL
						|| Math.abs(loc.getZ() - sZ) > AXIS_TOL) {
					continue;
				}
				// Fore face at our aft face?
				if (Math.abs(loc.getX() - sAftX) > X_TOL) {
					continue;
				}
				double r = other.getForeRadius();
				if (r > bestRadius) {
					bestRadius = r;
				}
			}
		}
		return bestRadius;
	}

	private double calculateBaseCD(FlightConfiguration configuration, FlightConditions conditions,
			Map<RocketComponent, AerodynamicForces> forceMap, WarningSet warningSet) {
		ensureCalcMap(configuration);
		GeometryCache geom = geometry(configuration);

		double mach = conditions.getMach();
		double base = calculateBaseCD(mach, conditions);
		double total = 0;
		double fLam = 0;
		double baseLam = 0;

		// Chapman (1950) NACA TN 2137 laminar base drag correction.
		//
		// For "perfect finish" rockets, where the surface is smooth enough for the
		// boundary layer to remain laminar over a significant fraction of the body,
		// the Devan-Ashwood turbulent correlation overestimates base drag at high Mach
		// (MAPE 44% vs TN 3393 laminar data). The Chapman laminar formula
		// Cpb_lam = C_LAM / (M² × √Re_L) correctly captures the faster Mach decay
		// of laminar base pressure (laminar BL → less shear-layer mixing → lower
		// base suction than turbulent).
		//
		// The correction is blended by the local laminar fraction: a fully laminar
		// body uses Chapman exclusively; a partially laminar body interpolates.
		// For non-perfect-finish rockets the laminar fraction is negligibly small
		// (turbulent trip from surface roughness) so this path is never activated.
		if (configuration.getRocket().isPerfectFinish() && !conditions.isForceTurbulentBL()
				&& mach > ChapmanKorstBaseDrag.LAM_BLEND_LOW) {
			double velocity = conditions.getVelocity();
			double nu = conditions.getAtmosphericConditions().getKinematicViscosity();
			double L = configuration.getLengthAerodynamic();
			if (L > 1e-4 && velocity > 1e-3 && nu > 1e-10) {
				double reL = velocity * L / nu;
				double f = laminarFraction(mach, L, velocity, nu);
				if (f > 0.01) {
					fLam = f;
					baseLam = ChapmanKorstBaseDrag.blendedLaminarBaseDrag(mach, reL);
				}
			}
		}

		// Power-on base drag: the exhaust plume fills only the aft-most core base,
		// so the reduction is applied there (after the laminar blend), not to fin
		// trailing edges, forward steps or pod bases.
		double powerOnMultiplier = computePowerOnBaseDragMultiplier(conditions);

		InstanceMap imap = configuration.getActiveInstances();
		for (Map.Entry<RocketComponent, ArrayList<InstanceContext>> entry : imap.entrySet()) {
			RocketComponent c = entry.getKey();

			if (c.isCDOverridden() || c.isCDOverriddenByAncestor()) {
				continue;
			}

			int instanceCount = entry.getValue().size();

			// Base drag for symmetric components (body tubes, nose cones, transitions)
			if (c instanceof SymmetricComponent) {
				BaseGeometry bg = geom.bases.get(c);
				if (bg == null) {
					continue;
				}

				// A boundary layer thicker than that of the base-drag calibration
				// bodies raises base pressure (Chapman-Korst / ESDU 77021). The factor
				// uses the turbulent momentum thickness, so it scales only the turbulent
				// part: Chapman's laminar correlation (NACA TN 2137) already carries its
				// own Reynolds dependence.
				double blFactor = boundaryLayerBaseFactor(bg.xBase, geom.referenceBodyRadius, conditions);
				double turbulentBase;
				if (AblationConfig.forebodyViscousBaseDrag) {
					// Base drag set by the viscous forebody drag, fins included (Hoerner Eq. 3-34);
					// it replaces the finned-body augmentation (see forebodyViscousBaseCD).
					double cfb = forebodyViscousDragCoefficient(bg, conditions.getRefArea());
					turbulentBase = forebodyViscousBaseCD(mach, cfb, blFactor);
				} else {
					turbulentBase = base * blFactor;
				}
				double correctedBase = fLam * baseLam + (1.0 - fLam) * turbulentBase;

				// Viswanath (1996) boattail factor, for a boattail that is this component
				// or sits immediately upstream of it. Geometry-only, so precomputed
				// (1.0 when it does not apply).
				correctedBase *= bg.boattailFactor(mach);

				// Finned-body base drag augmentation: fins at the base disrupt wake
				// recompression, increasing base suction.  ADA636861 (Basic Finner)
				// and Hoerner Ch.16 show 40-60% higher base drag for finned bodies.
				// With the forebody-viscous law it is kept only above the transonic plateau: up to
				// M 1.3 Hart's free flights (RM L52E06 Figs. 7-8) show fins at the base LOWERING the
				// base drag, which the fins' friction in C_fB carries, while at M 1.5 and 2.0 Spahr &
				// Dickey (NACA TN 2360, cited by Hart) measured tail surfaces raising it.
				double finned = bg.finned.factor(mach);
				if (AblationConfig.forebodyViscousBaseDrag) {
					finned = 1.0 + viscousBaseHandover(mach) * (finned - 1.0);
				}
				// Supersonically the fins' trailing-edge expansion law (Love, NACA RM L53C02) takes
				// over from the multiplicative augmentation across the Hart / Spahr onset band.
				double teWeight = FinnedBaseGeometry.trailingEdgeLawWeight(mach);
				if (teWeight > 0) {
					finned = 1.0 + (1.0 - teWeight) * (finned - 1.0);
				}
				correctedBase *= finned;
				if (teWeight > 0) {
					correctedBase += teWeight * bg.finned.trailingEdgeIncrement(mach);
				}

				// The base pressure cannot fall below vacuum: Devan-Ashwood's constant A, and the
				// finned-body factor on top of it, would cross that bound (see vacuumBaseCD).
				correctedBase = Math.min(correctedBase, vacuumBaseCD(mach));

				if (bg.plumeBase) {
					correctedBase *= powerOnMultiplier;
				}

				double cd = correctedBase * bg.area / conditions.getRefArea();
				total += instanceCount * cd;
				AerodynamicForces f = forceMap != null ? forceMap.get(c) : null;
				if (f != null) {
					f.setBaseCD(cd);
				}
			} else if (c.isAerodynamic()) {
				// Base drag for non-symmetric components (fins, etc.). Fins charge their blunt
				// trailing edge as a two-dimensional base, which needs their own friction.
				double cd = calcMap.get(c).calculateComponentBaseCD(conditions,
						Math.min(fLam * baseLam + (1.0 - fLam) * base, vacuumBaseCD(mach)),
						componentFriction.getOrDefault(c, 0.0), warningSet);
				if (cd > 0) {
					total += cd * instanceCount;
					AerodynamicForces f = forceMap != null ? forceMap.get(c) : null;
					if (f != null) {
						f.setBaseCD(cd);
					}
				}
			}
		}

		return total;
	}

	/**
	 * Largest possible base drag coefficient, on the base area: the base pressure at
	 * vacuum, -Cp = 2 / (gamma M^2) (Hoerner, "Fluid-Dynamic Drag", 1965, p. 16-6, Eq. 10).
	 * <p>
	 * It caps every base, and is active from about M 2.6 for fin cans on an expanding sleeve,
	 * M 3.5 for four-fin bases and M 4.4 for plain bases, where the base pressure is then
	 * taken as zero; measured base-drag ratios stay below 0.73 of vacuum at M 3 and 0.92 at
	 * M 5 (Hoerner 1965, fig. 16-6). See SUPERSONIC_MODELING.md, Known limitations.
	 */
	static double vacuumBaseCD(double mach) {
		if (mach <= 0) {
			return Double.POSITIVE_INFINITY;
		}
		return 2.0 / (AtmosphericConditions.GAMMA * mach * mach);
	}

	// ==================== Forebody-viscous base drag (AblationConfig.forebodyViscousBaseDrag) ====================
	//
	// Hoerner, "Fluid-Dynamic Drag" (1965), Ch. III Sec. 8, Eqs. 33-34 and Fig. 37: the boundary
	// layer arriving at the base "insulates" the dead-air region from the outer flow, so the base
	// drag falls with the viscous forebody drag C_fB = D_viscous / (q S_B), as C_fB^(-1/2). C_fB
	// "is meant to include any drag caused by roughness or protuberances". Ch. XVI Sec. 2 and
	// Fig. 16-5: the "transonic" base drag (M 1 to about 1.5) correlates with the same parameter,
	// in a function "very similar" to that of Fig. 3-37.
	//
	// The level is anchored to free flight rather than to Hoerner's coefficient 0.029, which comes
	// from support-mounted tunnel models: Hart, NACA RM L52E06 (1952), measured CD_B = 0.158 at
	// M 0.68-0.88 on the sting-free finless ogive-cylinder of fineness 11 (configuration A), and a
	// 40% LOWER base suction subsonically when the same body carried a rear sting; 0.6 x 0.158 =
	// 0.095 is Hoerner's 0.029 / sqrt(C_fB) for this body. The same free flights show that four
	// rectangular fins at the base REDUCE the base drag (configuration C: 0.121, 23% lower), which
	// the fins' own skin friction in C_fB reproduces (0.129) and the finned-body augmentation
	// contradicts.
	//
	// Above the transonic plateau the supersonic correlation and its Chapman-Korst boundary-layer
	// factor (boundaryLayerBaseFactor) take over between M 1.3 and 1.5.

	/**
	 * Base drag coefficient of Hart configuration A (NACA RM L52E06 Fig. 8, sting-free free flight,
	 * fineness-11 ogive-cylinder, flat base, Re_L 1.5e7-4.5e7), read from the faired curve:
	 * 0.158 from M 0.68 to 0.88, peak 0.247 at M 1.05, 0.228 from M 1.15 to 1.28.
	 */
	static final double HART_SUBSONIC_BASE_CD = 0.158;
	static final double HART_PEAK_MACH = 1.05;
	static final double HART_PEAK_BASE_CD = 0.247;
	static final double HART_PLATEAU_MACH = 1.25;
	static final double HART_PLATEAU_BASE_CD = 0.228;
	/** Mach number up to which the Hart subsonic level holds (end of its flat part). */
	static final double HART_FLAT_MACH = 0.88;
	/**
	 * Viscous forebody drag coefficient C_fB of Hart configuration A as this calculator computes
	 * it (body friction with the form factor, on the base area) at M 0.8 and the flight Reynolds
	 * number 2.1e7 (RM L52E06 Fig. 5); derived by BaseDragForebodyViscousTest#hartReferenceCfB.
	 * Hart's own all-turbulent estimate in Fig. 12 is 0.10.
	 */
	static final double HART_REFERENCE_CFB = 0.0986;
	/** Mach band over which the viscous (C_fB) scaling hands over to the supersonic correlation. */
	static final double VISCOUS_BASE_HANDOVER_LOW = 1.3;
	static final double VISCOUS_BASE_HANDOVER_HIGH = 1.5;

	/** C1 polynomial for the free-flight reference curve between HART_FLAT_MACH and BASE_BLEND_HIGH. */
	private static final double[] hartBasePoly;

	static {
		double supValue = BASE_DRAG_A + BASE_DRAG_B / (BASE_BLEND_HIGH * BASE_BLEND_HIGH);
		double supDeriv = -2.0 * BASE_DRAG_B / (BASE_BLEND_HIGH * BASE_BLEND_HIGH * BASE_BLEND_HIGH);
		PolyInterpolator interp = new PolyInterpolator(
				new double[] { HART_FLAT_MACH, HART_PEAK_MACH, HART_PLATEAU_MACH, BASE_BLEND_HIGH },
				new double[] { HART_FLAT_MACH, HART_PEAK_MACH, BASE_BLEND_HIGH });
		hartBasePoly = interp.interpolator(HART_SUBSONIC_BASE_CD, HART_PEAK_BASE_CD, HART_PLATEAU_BASE_CD,
				supValue, 0.0, 0.0, supDeriv);
	}

	/**
	 * Free-flight reference base drag curve for the forebody-viscous law: the Hart configuration A
	 * level up to M 1.5 (held at its M 0.68 value below, Hoerner Ch. XVI calling the subsonic rise
	 * "comparatively modest"), the Devan-Ashwood correlation above.
	 *
	 * @param m Mach number
	 * @return base drag coefficient on the base area, for C_fB = HART_REFERENCE_CFB
	 */
	static double hartReferenceBaseCD(double m) {
		if (m <= HART_FLAT_MACH) {
			return HART_SUBSONIC_BASE_CD;
		}
		if (m >= BASE_BLEND_HIGH) {
			return calculateBaseCD(m);
		}
		return PolyInterpolator.eval(m, hartBasePoly);
	}

	/**
	 * Turbulent base drag coefficient (on the base area) from the viscous forebody drag:
	 * <pre>
	 *   CD_B = CD_B,Hart(M) * [ (1 - s) min(1, sqrt(C_fB,Hart / C_fB)) + s * f_CK ]
	 * </pre>
	 * with s a smoothstep from M 1.3 to 1.5 and f_CK the supersonic Chapman-Korst factor. Like that
	 * factor the C_fB scaling only lowers the base drag: for forebodies thinner than Hart's the data
	 * of Hoerner Figs. 3-37 and 16-5 scatter widely and the free-flight level is kept.
	 *
	 * @param mach     Mach number
	 * @param cfb      viscous forebody drag coefficient on the base disk area
	 * @param ckFactor supersonic boundary-layer factor (boundaryLayerBaseFactor)
	 * @return base drag coefficient on the base area
	 */
	static double forebodyViscousBaseCD(double mach, double cfb, double ckFactor) {
		double viscous = cfb > HART_REFERENCE_CFB ? Math.sqrt(HART_REFERENCE_CFB / cfb) : 1.0;
		double s = viscousBaseHandover(mach);
		return hartReferenceBaseCD(mach) * ((1.0 - s) * viscous + s * ckFactor);
	}

	/** Weight of the supersonic base-drag treatment: smoothstep from M 1.3 to 1.5. */
	static double viscousBaseHandover(double mach) {
		return smoothstep((mach - VISCOUS_BASE_HANDOVER_LOW) / (VISCOUS_BASE_HANDOVER_HIGH - VISCOUS_BASE_HANDOVER_LOW));
	}

	/**
	 * Viscous forebody drag coefficient C_fB of a base (Hoerner 1965 Eq. 3-33): the friction drag
	 * of every component ahead of the base on its axis, fins included, plus the drag of rail
	 * buttons and launch lugs on it, referred to the base disk area pi R_aft^2. For a cylinder
	 * C_fB = 4 theta / R, so it measures the momentum thickness of the boundary layer at the rim,
	 * which is why the disk and not the exposed annulus is the reference.
	 */
	private double forebodyViscousDragCoefficient(BaseGeometry bg, double refArea) {
		if (bg.forebody == null || bg.diskArea <= MathUtil.EPSILON) {
			return 0.0;
		}
		double sum = 0;
		for (int i = 0; i < bg.forebody.length; i++) {
			RocketComponent c = bg.forebody[i];
			Double fr = componentFriction.get(c);
			Double pr = protuberancePressure.get(c);
			double cd = (fr != null ? fr : 0.0) + (pr != null ? pr : 0.0);
			sum += bg.forebodyWeights[i] * cd;
		}
		return sum * refArea / bg.diskArea;
	}

	/**
	 * Components ahead of the base of {@code s} on the same axis, with the number of their
	 * instances per instance of {@code s}: body components whose instances are coaxial with the
	 * first instance of {@code s}, and fins, rail buttons and launch lugs mounted on such bodies.
	 */
	private static void collectForebody(BaseGeometry bg, SymmetricComponent s, ArrayList<InstanceContext> sContexts,
			InstanceMap imap) {
		if (sContexts == null || sContexts.isEmpty()) {
			return;
		}
		CoordinateIF sLoc = sContexts.get(0).getLocation();
		double xBase = sLoc.getX() + s.getLength();
		List<RocketComponent> comps = new ArrayList<>();
		List<Double> weights = new ArrayList<>();
		for (Map.Entry<RocketComponent, ArrayList<InstanceContext>> e : imap.entrySet()) {
			RocketComponent c = e.getKey();
			if (!c.isAerodynamic() || c.isCDOverridden() || c.isCDOverriddenByAncestor()) {
				continue;
			}
			ArrayList<InstanceContext> contexts = e.getValue();
			double weight;
			if (c instanceof SymmetricComponent) {
				weight = countCoaxialAhead(contexts, sLoc, xBase);
			} else {
				RocketComponent parent = c.getParent();
				ArrayList<InstanceContext> parentContexts = parent != null ? imap.get(parent) : null;
				if (!(parent instanceof SymmetricComponent) || parentContexts == null || parentContexts.isEmpty()
						|| contexts.isEmpty() || contexts.get(0).getLocation().getX() >= xBase) {
					continue;
				}
				weight = countCoaxialAhead(parentContexts, sLoc, xBase)
						* (double) contexts.size() / parentContexts.size();
			}
			if (weight > 0) {
				comps.add(c);
				weights.add(weight);
			}
		}
		bg.forebody = comps.toArray(new RocketComponent[0]);
		bg.forebodyWeights = new double[weights.size()];
		for (int i = 0; i < weights.size(); i++) {
			bg.forebodyWeights[i] = weights.get(i);
		}
	}

	/** Number of the given instances that lie on the axis of {@code axis} and start ahead of {@code xBase}. */
	private static int countCoaxialAhead(ArrayList<InstanceContext> contexts, CoordinateIF axis, double xBase) {
		int n = 0;
		for (InstanceContext ctx : contexts) {
			CoordinateIF loc = ctx.getLocation();
			if (Math.abs(loc.getY() - axis.getY()) <= AXIS_TOL && Math.abs(loc.getZ() - axis.getZ()) <= AXIS_TOL
					&& loc.getX() < xBase - AFT_MOST_TOL) {
				n++;
			}
		}
		return n;
	}

	/**
	 * Compute the finned-body base drag augmentation factor for a symmetric
	 * component that exposes base area.  If fins are mounted on this component
	 * (or on an adjacent component sharing the aft face), the base drag is
	 * increased to account for fin-wake interference.
	 *
	 * @param s     the symmetric component whose base is exposed
	 * @param imap  active instance map (to search for fins on adjacent pods)
	 * @param mach  freestream Mach number
	 * @return augmentation multiplier >= 1.0
	 */
	static double calculateFinnedBaseAugmentation(SymmetricComponent s,
			ArrayList<InstanceContext> sContexts, InstanceMap imap, double mach) {
		return finnedBaseGeometry(s, sContexts, imap).factor(mach);
	}

	/**
	 * Geometry-only part of the finned-base augmentation: the fins that sit at
	 * the aft face of {@code s}.
	 */
	private static FinnedBaseGeometry finnedBaseGeometry(SymmetricComponent s,
			ArrayList<InstanceContext> sContexts, InstanceMap imap) {
		// Count fins on this component and its children
		int totalFinCount = 0;
		double maxSpan = 0;
		double bodyRadius = s.getAftRadius();
		boolean hasRoundedFin = false;
		List<double[]> teTerms = new ArrayList<>();

		// Check children of this component for FinSets
		double sAftX = s.toAbsolute(new Coordinate(s.getLength(), 0, 0))[0].getX();
		for (int i = 0; i < s.getChildCount(); i++) {
			RocketComponent child = s.getChild(i);
			if (child instanceof FinSet) {
				FinSet fin = (FinSet) child;
				if (finTrailingEdgeNearAftFace(s, sAftX, fin)) {
					totalFinCount += fin.getFinCount();
					teTerms.add(trailingEdgeTerms(fin));
					maxSpan = Math.max(maxSpan, fin.getSpan());
					hasRoundedFin |= fin.getCrossSection() == FinSet.CrossSection.ROUNDED;
				}
			}
		}

		// Also check parent's children (fins may be siblings of a
		// transition/boattail at the aft end). Additionally, for boattail
		// components with significant taper (>5%), check the immediately
		// preceding sibling's children — fins on the body tube right before
		// a boattail still affect the base wake.
		RocketComponent parent = s.getParent();
		if (parent != null && totalFinCount == 0) {
			boolean realBoattail = s instanceof Transition
					&& s.getForeRadius() > MathUtil.EPSILON
					&& (s.getForeRadius() - s.getAftRadius()) / s.getForeRadius() > 0.05;
			RocketComponent prevSibling = null;
			for (int i = 0; i < parent.getChildCount(); i++) {
				RocketComponent sibling = parent.getChild(i);
				if (sibling == s && realBoattail) {
					// Found ourselves — check the immediately preceding sibling
					if (prevSibling != null) {
						for (int j = 0; j < prevSibling.getChildCount(); j++) {
							RocketComponent nephew = prevSibling.getChild(j);
							if (nephew instanceof FinSet) {
								FinSet fin = (FinSet) nephew;
								totalFinCount += fin.getFinCount();
								teTerms.add(trailingEdgeTerms(fin));
								maxSpan = Math.max(maxSpan, fin.getSpan());
								hasRoundedFin |= fin.getCrossSection() == FinSet.CrossSection.ROUNDED;
							}
						}
					}
				}
				if (sibling instanceof FinSet) {
					FinSet fin = (FinSet) sibling;
					totalFinCount += fin.getFinCount();
					teTerms.add(trailingEdgeTerms(fin));
					maxSpan = Math.max(maxSpan, fin.getSpan());
					hasRoundedFin |= fin.getCrossSection() == FinSet.CrossSection.ROUNDED;
				}
				prevSibling = sibling;
			}
		}

		// Search the instance map for FinSets in coaxial pods whose axial
		// position places them near this component's aft face (fin cans in
		// PodSets).  Only count fins that are geometrically near the base —
		// not fins on a completely different stage or body section.
		if (totalFinCount == 0 && imap != null && sContexts != null && !sContexts.isEmpty()) {
			CoordinateIF sLoc = sContexts.get(0).getLocation();
			double sAftInstanceX = sLoc.getX() + s.getLength();
			final double X_TOL = 0.05;  // 50 mm — generous tolerance for fin proximity

			for (Map.Entry<RocketComponent, ArrayList<InstanceContext>> entry : imap.entrySet()) {
				RocketComponent c = entry.getKey();
				if (!(c instanceof FinSet)) continue;
				// Check if any instance of this fin is near s's aft face
				for (InstanceContext ctx : entry.getValue()) {
					double finX = ctx.getLocation().getX();
					// Fin is "near" the base if it overlaps or is within tolerance
					// of the aft face.  FinSets have their origin at the root LE,
					// so finX is the leading edge; finX + rootChord is trailing edge.
					double finTE = finX + ((FinSet) c).getLength();
					// Fin affects base drag if its trailing edge is near s's aft face
					if (Math.abs(finTE - sAftInstanceX) < X_TOL
							|| (finX < sAftInstanceX && finTE >= sAftInstanceX - X_TOL)) {
						FinSet fin = (FinSet) c;
						totalFinCount += fin.getFinCount();
						teTerms.add(trailingEdgeTerms(fin));
						maxSpan = Math.max(maxSpan, fin.getSpan());
						hasRoundedFin |= fin.getCrossSection() == FinSet.CrossSection.ROUNDED;
						break;  // counted this FinSet, move to next
					}
				}
			}
		}

		if (totalFinCount == 0 || bodyRadius < MathUtil.EPSILON) {
			return FinnedBaseGeometry.NONE;
		}
		return new FinnedBaseGeometry(totalFinCount, maxSpan, bodyRadius, hasRoundedFin,
				hasExpandingFinCanSleeve(s), teTerms.toArray(new double[0][]));
	}

	/**
	 * Geometric terms of a fin set for the trailing-edge base law ({@link #FINNED_BASE_TE_K}):
	 * {(n / 4) cos^2(Lambda_TE), trailing-edge bevel angle (rad), blunt fraction of the trailing
	 * edge}. A bevel turns the surface flow through its angle; a blunt trailing edge turns it at the
	 * corner to the two-dimensional base pressure ({@link #trailingEdgeAngle}).
	 */
	static double[] trailingEdgeTerms(FinSet fin) {
		double thickness = fin.getThickness();
		double span = fin.getSpan();
		if (thickness <= 0 || span <= MathUtil.EPSILON) {
			return new double[] { 0, 0, 0 };
		}
		double meanChord = fin.getPlanformArea() / span;
		double bevelAngle = 0;
		double blunt = 0;
		double stated = fin.getTrailingEdgeThickness();
		switch (fin.getCrossSection()) {
			case AIRFOIL:
				// biconvex: surface slope 2 t/c at the trailing edge
				bevelAngle = 2 * thickness / Math.max(meanChord, MathUtil.EPSILON);
				break;
			case HEXAGONAL: {
				double x3 = fin.getTrailingEdgeBevelLength();
				if (Double.isNaN(x3)) {
					double x1 = fin.getLeadingEdgeBevelLength();
					x3 = Double.isNaN(x1) ? 0.5 * meanChord : Math.min(x1, 0.5 * meanChord);
				}
				bevelAngle = x3 > MathUtil.EPSILON ? Math.atan(0.5 * thickness / x3) : 0;
				blunt = x3 > MathUtil.EPSILON ? 0 : 1;
				break;
			}
			case ROUNDED:
				// charged as half a blunt base, as in FinSetCalc
				blunt = 0.5;
				break;
			default:
				blunt = 1;
				break;
		}
		if (!Double.isNaN(stated)) {
			blunt = MathUtil.clamp(stated / thickness, 0, 1);
			if (blunt >= 1) {
				bevelAngle = 0;
			}
		}
		// Trailing-edge sweep from the outline: the last two points run from the tip to the root
		// trailing edge.
		CoordinateIF[] points = fin.getFinPoints();
		double cos2 = 1.0;
		if (points.length >= 2) {
			CoordinateIF tip = points[points.length - 2];
			CoordinateIF root = points[points.length - 1];
			double dx = root.getX() - tip.getX();
			double dy = root.getY() - tip.getY();
			double len2 = dx * dx + dy * dy;
			if (len2 > MathUtil.EPSILON) {
				cos2 = dy * dy / len2;
			}
		}
		return new double[] { fin.getFinCount() / 4.0 * cos2, bevelAngle, blunt };
	}

	/**
	 * Turning angle of the surface flow at a fin trailing edge: the bevel angle, or for a blunt
	 * trailing edge the Prandtl-Meyer turn, in linear theory dtheta = -Cp beta / 2, that brings the
	 * flow to the two-dimensional base pressure ({@link TwoDimensionalBaseDrag}), whichever is
	 * larger; held at {@link #FINNED_BASE_TE_MAX_ANGLE}.
	 */
	static double trailingEdgeAngle(double[] terms, double mach) {
		double beta = Math.sqrt(Math.max(mach * mach - 1, 0));
		double bluntAngle = terms[2] * TwoDimensionalBaseDrag.referenceCurve(mach) * beta / 2;
		return Math.min(Math.max(terms[1], bluntAngle), FINNED_BASE_TE_MAX_ANGLE);
	}

	/** Sum over fin sets of (n / 4) cos^2(Lambda_TE) theta_TE at the Mach number. */
	static double trailingEdgeExpansion(double[][] terms, double mach) {
		double sum = 0;
		for (double[] t : terms) {
			sum += t[0] * trailingEdgeAngle(t, mach);
		}
		return sum;
	}

	/** Fins found at a component's aft face, for the finned-base augmentation. */
	private static final class FinnedBaseGeometry {
		static final FinnedBaseGeometry NONE = new FinnedBaseGeometry(0, 0, 0, false, false, new double[0][]);

		final int finCount;
		final double maxSpan;
		final double bodyRadius;
		final boolean roundedFin;
		final boolean expandingSleeve;
		/** Trailing-edge terms of each fin set ({@link #trailingEdgeTerms}). */
		final double[][] teTerms;

		FinnedBaseGeometry(int finCount, double maxSpan, double bodyRadius, boolean roundedFin,
				boolean expandingSleeve, double[][] teTerms) {
			this.finCount = finCount;
			this.maxSpan = maxSpan;
			this.bodyRadius = bodyRadius;
			this.roundedFin = roundedFin;
			this.expandingSleeve = expandingSleeve;
			this.teTerms = teTerms;
		}

		/**
		 * Weight of the trailing-edge law against the multiplicative augmentation: 0 up to
		 * {@link #FINNED_BASE_ONSET_LOW}, 1 from {@link #FINNED_BASE_ONSET_HIGH}; 0 when the law is
		 * switched off.
		 */
		static double trailingEdgeLawWeight(double mach) {
			if (!AblationConfig.finnedBaseTrailingEdgeLaw) {
				return 0;
			}
			return smoothstep((mach - FINNED_BASE_ONSET_LOW) / (FINNED_BASE_ONSET_HIGH - FINNED_BASE_ONSET_LOW));
		}

		/**
		 * Base drag coefficient (on the base area) added by the fins' trailing-edge expansion,
		 * {@link #FINNED_BASE_TE_K}; the span factor of {@link #factor} carries small fins.
		 */
		double trailingEdgeIncrement(double mach) {
			if (AblationConfig.disableFinnedBaseCore || finCount == 0 || bodyRadius < MathUtil.EPSILON) {
				return 0;
			}
			double m = Math.max(mach, FINNED_BASE_TE_MIN_MACH);
			double spanFactor = MathUtil.clamp(maxSpan / bodyRadius, 0.3, 1.0);
			return FINNED_BASE_TE_K * spanFactor * trailingEdgeExpansion(teTerms, m) / (m * m - 1);
		}

		double factor(double mach) {
			// Model-sensitivity knob (AblationConfig); off in production, and setting it
			// raises Warning.ABLATION_ACTIVE. It disables the finned-body base augmentation.
			if (AblationConfig.disableFinnedBaseCore) {
				return 1.0;
			}
			// Fins near the base disrupt wake recompression at all speeds, but the
			// effect is modest at subsonic (Hoerner Ch. 16: ~10-20%) and strongest
			// at supersonic (ADA636861: ~40-60%).  Below M=0.2 the effect is negligible.
			if (mach < 0.2 || finCount == 0 || bodyRadius < MathUtil.EPSILON) {
				return 1.0;
			}

			// Mach-dependent ramp with subsonic and supersonic regimes:
			//   M < 0.2:  factor = 0     (no augmentation)
			//   M 0.2-0.8: ramp 0 → 0.30 (Hoerner Ch. 16: subsonic ~10-20%)
			//   M 0.8-1.3: ramp 0.30 → 1.0 (shock-wake interaction strengthens)
			//   M 1.3-3.0: factor = 1.0  (full augmentation)
			//   M > 3.0:   factor = 3/M  (fins submerged in body shock cone)
			double machFactor;
			double subsonicLevel = AblationConfig.subsonicFinnedBaseLevel;
			if (mach < 0.8) {
				machFactor = subsonicLevel * (mach - 0.2) / 0.6;
			} else if (mach < 1.3) {
				machFactor = subsonicLevel + (1.0 - subsonicLevel) * (mach - 0.8) / 0.5;
			} else if (mach < 3.0) {
				machFactor = 1.0;
			} else {
				machFactor = 3.0 / mach;
			}
			double baseScale = FINNED_BASE_K;
			if (roundedFin && mach < ROUNDED_FIN_FADE_HIGH && AblationConfig.finnedBaseRoundedFinRamp) {
				double roundedMachFactor = mach < 0.8
						? AblationConfig.roundedFinRampLevel * (mach - 0.2) / 0.6
						: Math.min(1.0, AblationConfig.roundedFinRampLevel + roundedRampRise() * (mach - 0.8) / 0.5);
				if (!expandingSleeve && mach < 0.8) {
					double lowSubsonicBoost = AblationConfig.roundedFinLowSubsonicBoost * MathUtil.clamp((mach - 0.2) / 0.4, 0.0, 1.0)
							* (1.0 - smoothstep(MathUtil.clamp((mach - 0.65) / 0.15, 0.0, 1.0)));
					roundedMachFactor = Math.max(roundedMachFactor, lowSubsonicBoost);
				}
				machFactor = Math.max(machFactor, roundedMachFactor);
			}
			if (roundedFin && mach < ROUNDED_FIN_FADE_HIGH && AblationConfig.finnedBaseRoundedFinScale) {
				// The rounded-fin scale hands back to the generic one through a C1
				// ramp instead of stepping from 1.0 (or 0.70) to 0.55 at M 1.3.
				double roundedScale = expandingSleeve ? 0.70 : AblationConfig.roundedFinnedBaseK;
				double keep = 1.0 - smoothstep((mach - ROUNDED_FIN_FADE_LOW)
						/ (ROUNDED_FIN_FADE_HIGH - ROUNDED_FIN_FADE_LOW));
				baseScale = Math.max(baseScale, FINNED_BASE_K + keep * (roundedScale - FINNED_BASE_K));
			}
			if (!roundedFin && finCount >= 4 && mach < 1.3 && AblationConfig.finnedBaseFourFinRamp) {
				double fourFinMachFactor = mach < 0.8
						? 0.38 * (mach - 0.2) / 0.6
						: 0.38 + 0.62 * (mach - 0.8) / 0.5;
				machFactor = Math.max(machFactor, fourFinMachFactor);
			}
			if (finCount >= 4 && expandingSleeve && AblationConfig.finnedBaseSleeveScale) {
				baseScale = Math.max(baseScale, AblationConfig.finCanSleeveBaseK);
			}
			if (!AblationConfig.finnedBaseSubsonicAugmentation) {
				// Hart, NACA RM L52E06 Figs. 7-8: fins at the base lower the base drag
				// from M 0.7 to 1.3; Spahr & Dickey, NACA TN 2360: they raise it at M 1.5.
				machFactor *= smoothstep((mach - FINNED_BASE_ONSET_LOW)
						/ (FINNED_BASE_ONSET_HIGH - FINNED_BASE_ONSET_LOW));
			}

			double finFactor;
			if (AblationConfig.finnedBaseFinCountSaturation) {
				// Fin-count saturation: wake disruption is not linear in fin count.
				// Three fins already divide the base shear layer into multiple corner-wake
				// sectors, so they produce nearly the same base-pressure deficit as four
				// fins. Normalize the saturating curve so the 4-fin Basic Finner anchor is
				// unchanged, while 3-fin HPR airframes are not under-counted.
				double fourFinAnchor = 1.0 - Math.exp(-4.0 / 1.4);
				finFactor = (1.0 - Math.exp(-finCount / 1.4)) / fourFinAnchor;
				finFactor = MathUtil.clamp(finFactor, 0.0, 1.25);
			} else {
				finFactor = Math.min(finCount / 4.0, 1.5);
			}

			// Span factor: fins that extend far from the body affect the base more.
			// Normalize by body radius; cap at 1.0 for span/radius >= 1.0.
			double spanFactor = MathUtil.clamp(maxSpan / bodyRadius, 0.3, 1.0);

			return 1.0 + baseScale * finFactor * spanFactor * machFactor;
		}
	}

	/**
	 * Rise of the rounded-fin Mach factor from M 0.8 to 1.3. The production value keeps the literal
	 * 0.05, which 1.0 - 0.95 does not reproduce bit for bit (SimulationGoldenOutputTest).
	 */
	private static double roundedRampRise() {
		double level = AblationConfig.roundedFinRampLevel;
		return level == AblationConfig.DEFAULT_ROUNDED_FIN_RAMP_LEVEL ? 0.05 : 1.0 - level;
	}

	private static boolean finTrailingEdgeNearAftFace(SymmetricComponent s, double sAftX, FinSet fin) {
		// Tail fins do not need to be mathematically flush with the base to disrupt
		// the near wake.  Use a small absolute tolerance for model-scale fixtures and
		// a body-scale aft region for HPR tail fins/fin cans, while still excluding
		// forward wings like AGARD-B's mid-body delta wing.
		double xTol = Math.max(0.05, 2.5 * s.getAftRadius());
		double finLeadX = fin.toAbsolute(new Coordinate(0, 0, 0))[0].getX();
		double finTeX = fin.toAbsolute(new Coordinate(fin.getLength(), 0, 0))[0].getX();
		return Math.abs(finTeX - sAftX) < xTol || (finLeadX < sAftX && finTeX >= sAftX - xTol);
	}

	private static boolean hasExpandingFinCanSleeve(SymmetricComponent s) {
		if (!(s instanceof BodyTube)) {
			return false;
		}
		RocketComponent parent = s.getParent();
		if (parent == null) {
			return false;
		}
		RocketComponent prevSibling = null;
		for (int i = 0; i < parent.getChildCount(); i++) {
			RocketComponent child = parent.getChild(i);
			if (child == s && prevSibling instanceof Transition shoulder) {
				double radiusStep = shoulder.getAftRadius() - shoulder.getForeRadius();
				return radiusStep > 0.0
						&& Math.abs(shoulder.getAftRadius() - s.getForeRadius()) < 0.003
						&& shoulder.getLength() <= 0.035;
			}
			prevSibling = child;
		}
		return false;
	}

	/**
	 * Boundary-layer base-drag factor for the component {@code s} (see the
	 * BL_* constants), with the same inputs as the production base-drag path:
	 * the base station X and the core-stack body radius
	 * ({@code GeometryCache.referenceBodyRadius}). It returns a factor &lt;= 1
	 * because a thicker boundary layer lowers base drag.
	 *
	 * @param s              symmetric component whose base is exposed
	 * @param sContexts      active instance contexts for s (for absolute X)
	 * @param configuration  active flight configuration (for the body radius)
	 * @param conditions     current flight conditions (Mach, velocity, viscosity)
	 * @return multiplier in (0, 1]
	 */
	static double calculateThickBLBaseMultiplier(SymmetricComponent s,
			ArrayList<InstanceContext> sContexts,
			FlightConfiguration configuration,
			FlightConditions conditions) {
		return boundaryLayerBaseFactor(computeBaseStationX(s, sContexts),
				coreStack(configuration).maxRadius, conditions);
	}

	/**
	 * Base-drag factor for a boundary layer thicker than that of the base-drag
	 * calibration bodies:
	 * <pre>
	 *   f = 1 + ramp(M) * (min(1, g(theta/R) / g(theta_ref/R)) - 1)
	 *   g = 1 - k(M) sqrt(theta/R)       (ChapmanKorstBaseDrag.blReduction, ESDU 77021)
	 * </pre>
	 * with the turbulent flat-plate momentum thickness theta at the base station
	 * and R the body (reference) radius, so a boattail does not inflate the ratio.
	 * ramp(M) is a smoothstep from M 0.9 to 1.1; subsonic base drag is unchanged.
	 *
	 * @param xBase      BL development length: absolute X of the base station (m)
	 * @param bodyRadius body radius (m)
	 * @param conditions flight conditions
	 * @return factor in (0, 1]
	 */
	static double boundaryLayerBaseFactor(double xBase, double bodyRadius, FlightConditions conditions) {
		double mach = conditions.getMach();
		double ramp = smoothstep((mach - BL_BASE_MACH_LOW) / (BL_BASE_MACH_HIGH - BL_BASE_MACH_LOW));
		if (ramp <= 0.0 || xBase <= MathUtil.EPSILON || bodyRadius < MathUtil.EPSILON) {
			return 1.0;
		}
		double velocity = conditions.getVelocity();
		double nu = conditions.getAtmosphericConditions().getKinematicViscosity();
		if (velocity < 1e-3 || nu < 1e-10) {
			return 1.0;
		}
		double reX = velocity * xBase / nu;
		if (reX < 1e4) {
			return 1.0;
		}
		double thetaRatio = ChapmanKorstBaseDrag.momentumThickness(xBase, reX) / bodyRadius;
		double edgeMach = Math.max(mach, 1.0);
		double ratio = ChapmanKorstBaseDrag.blReduction(edgeMach, thetaRatio)
				/ ChapmanKorstBaseDrag.blReduction(edgeMach, BL_REFERENCE_THETA_OVER_R);
		return 1.0 + ramp * (Math.min(ratio, 1.0) - 1.0);
	}

	/**
	 * Fix C: slender-body supersonic pressure drag for long cylindrical bodies.
	 * Returns a whole-configuration Cdp (referenced to ref area) representing
	 * the body-scale viscous-inviscid pressure drag that classical smooth-
	 * cylinder theory sets to zero.
	 *
	 * Formula: Cdp = K * machFactor(M) * ldExcess, where ldExcess =
	 * clamp(bodyLD - LD_THRESHOLD, 0, LD_EXCESS_CAP) and machFactor is a
	 * smoothstep up from M=1.05 to M=1.3, held between M=1.3 and M=3.0, then
	 * decays to zero between M=3.0 and M=5.0.
	 *
	 * Gates (both required):
	 *   1. Body L/D > 15 (protects short HPR and typical mid-power designs).
	 *   2. M > 1.05 (no subsonic or transonic effect).
	 *
	 * The body length is that of the core (on-axis) stack, without pod or
	 * booster multiplicity.
	 *
	 * See class-level comment block on SLENDER_BODY_* for references and
	 * calibration notes.
	 *
	 * @param configuration active flight configuration
	 * @param conditions flight conditions
	 * @return slender-body Cdp contribution, referenced to ref area; zero if gated off
	 */
	static double calculateSlenderBodyPressureCD(FlightConfiguration configuration,
			FlightConditions conditions) {
		return slenderBodyPressureCD(coreStack(configuration).bodyTubeLength, conditions);
	}

	private static double slenderBodyPressureCD(double bodyLength, FlightConditions conditions) {
		double mach = conditions.getMach();
		// Decay-end Mach: model-sensitivity knob (AblationConfig); 5.0 in production, any
		// other value raises Warning.ABLATION_ACTIVE.
		double decayEnd = AblationConfig.slenderBodyDecayEndOverride;
		// Decay start must remain <= decay end; clamp defensively.
		double decayStart = Math.min(SLENDER_BODY_MACH_DECAY_START, decayEnd - 0.01);
		if (mach <= SLENDER_BODY_MACH_LOW) {
			return 0.0;
		}
		if (mach >= decayEnd) {
			return 0.0;
		}

		double refLength = conditions.getRefLength();
		if (refLength < MathUtil.EPSILON) {
			return 0.0;
		}

		double bodyLD = bodyLength / refLength;
		if (bodyLD <= SLENDER_BODY_LD_THRESHOLD) {
			return 0.0;
		}

		double machFactor;
		if (mach <= SLENDER_BODY_MACH_HIGH) {
			machFactor = smoothstep((mach - SLENDER_BODY_MACH_LOW)
					/ (SLENDER_BODY_MACH_HIGH - SLENDER_BODY_MACH_LOW));
		} else if (mach >= decayStart) {
			double t = (mach - decayStart)
					/ (decayEnd - decayStart);
			machFactor = 1.0 - smoothstep(t);
		} else {
			machFactor = 1.0;
		}

		double ldExcess = Math.min(bodyLD - SLENDER_BODY_LD_THRESHOLD,
				SLENDER_BODY_LD_EXCESS_CAP);
		return SLENDER_BODY_K * ldExcess * machFactor;
	}

	/** Radial tolerance for "on the rocket axis" / "coaxial" tests (m). */
	private static final double AXIS_TOL = 1.0e-4;

	/** Core (on-axis) body stack: no pods, boosters or other off-axis instances. */
	private static final class CoreStack {
		/** Axial extent covered by cylindrical core body tubes (overlaps counted once). */
		double bodyTubeLength;
		/** Largest core body radius: the reference body radius. */
		double maxRadius;
		/** Cylindrical core components and their summed lengths, for breakdown shares. */
		final Map<RocketComponent, Double> cylinderLengths = new IdentityHashMap<>();
		/**
		 * Sum of {@link #cylinderLengths}, accumulated in instance-map (component-tree) order:
		 * an IdentityHashMap iterates in identity-hash order, which changes from run to run.
		 */
		double cylinderLengthTotal;
	}

	/**
	 * Measure the core stack: the active SymmetricComponent instances that lie
	 * on the rocket axis, each counted once. Cylinders are components with
	 * fore ≈ aft radius (1% relative tolerance).
	 */
	private static CoreStack coreStack(FlightConfiguration configuration) {
		CoreStack stack = new CoreStack();
		List<double[]> intervals = new ArrayList<>();
		InstanceMap imap = configuration.getActiveInstances();
		for (Map.Entry<RocketComponent, ArrayList<InstanceContext>> entry : imap.entrySet()) {
			RocketComponent c = entry.getKey();
			if (!(c instanceof SymmetricComponent)) continue;
			SymmetricComponent sc = (SymmetricComponent) c;
			double fr = sc.getForeRadius();
			double ar = sc.getAftRadius();
			double rMax = Math.max(fr, ar);
			if (rMax < MathUtil.EPSILON) continue;
			boolean cylinder = Math.abs(fr - ar) / rMax < 0.01;
			for (InstanceContext ctx : entry.getValue()) {
				CoordinateIF loc = ctx.getLocation();
				if (Math.abs(loc.getY()) > AXIS_TOL || Math.abs(loc.getZ()) > AXIS_TOL) {
					continue;
				}
				stack.maxRadius = Math.max(stack.maxRadius, rMax);
				if (cylinder && sc.getLength() > 0) {
					intervals.add(new double[] { loc.getX(), loc.getX() + sc.getLength() });
					stack.cylinderLengths.merge(c, sc.getLength(), Double::sum);
					stack.cylinderLengthTotal += sc.getLength();
				}
			}
		}
		intervals.sort((a, b) -> Double.compare(a[0], b[0]));
		double end = Double.NEGATIVE_INFINITY;
		for (double[] iv : intervals) {
			double start = Math.max(iv[0], end);
			if (iv[1] > start) {
				stack.bodyTubeLength += iv[1] - start;
			}
			end = Math.max(end, iv[1]);
		}
		return stack;
	}

	/**
	 * Absolute X of this component's aft face, as the BL development length
	 * from the nose tip. Falls back to component length if no instance
	 * contexts are available (static tests).
	 */
	private static double computeBaseStationX(SymmetricComponent s,
			ArrayList<InstanceContext> sContexts) {
		if (sContexts != null && !sContexts.isEmpty()) {
			CoordinateIF loc = sContexts.get(0).getLocation();
			return loc.getX() + s.getLength();
		}
		return s.getLength();
	}

	// ==================== Geometry cache ====================
	//
	// Everything below depends only on the rocket geometry and the active stages,
	// not on the flight state, so it is computed once per configuration instead of
	// on every RK4 sub-step. The calculator instance is per simulation
	// (newInstance()), so the cache is instance-level and unsynchronized.

	private GeometryCache geometryCache = null;

	private GeometryCache geometry(FlightConfiguration configuration) {
		GeometryCache g = geometryCache;
		long stageMask = stageMask(configuration);
		if (g == null || g.configuration != configuration
				|| g.configModID != configuration.getModID()
				|| g.rocketModID != configuration.getRocket().getModID()
				|| g.stageMask != stageMask) {
			g = new GeometryCache(configuration, stageMask);
			geometryCache = g;
		}
		return g;
	}

	private static long stageMask(FlightConfiguration configuration) {
		long mask = 0;
		int n = configuration.getRocket().getStageCount();
		for (int i = 0; i < n; i++) {
			if (configuration.isStageActive(i)) {
				mask |= 1L << (i & 63);
			}
		}
		return mask;
	}

	/** Exposed base of one symmetric component. */
	private static final class BaseGeometry {
		/**
		 * Base-drag factor of the boattail ahead of this base: Viswanath's below M 1.3, the wake-closure
		 * ratio ({@link BoattailBasePressure}) from M 1.5, a smoothstep between.
		 */
		double boattailFactor(double mach) {
			if (boattail == null || mach <= FINNED_BASE_ONSET_LOW || !AblationConfig.boattailWakeClosure) {
				return viswanathFactor;
			}
			BoattailBasePressure closure = wakeClosure;
			if (closure == null) {
				closure = new BoattailBasePressure(boattail, m -> supersonicBaseCD(m, BASE_DRAG_A, true));
				wakeClosure = closure;
			}
			double w = smoothstep((mach - FINNED_BASE_ONSET_LOW) / (FINNED_BASE_ONSET_HIGH - FINNED_BASE_ONSET_LOW));
			double ratio = 1 - boattailProximity * (1 - closure.ratio(mach));
			return viswanathFactor + w * (ratio - viswanathFactor);
		}

		double area;
		double viswanathFactor = 1.0;
		/** The boattail acting on this base (this component or the one ahead of it), or null. */
		SymmetricComponent boattail;
		/** 1 - (share of the boattail's effect lost along a component behind it). */
		double boattailProximity;
		private BoattailBasePressure wakeClosure;
		FinnedBaseGeometry finned = FinnedBaseGeometry.NONE;
		double xBase;
		/** Base of the aft-most on-axis body component: the base the motor plume fills. */
		boolean plumeBase;
		/** Base disk area pi R_aft^2, the reference of the viscous forebody drag C_fB. */
		double diskArea;
		/** Components ahead of the base on its axis, and their instances per base instance. */
		RocketComponent[] forebody;
		double[] forebodyWeights;
	}

	private static final class GeometryCache {
		final FlightConfiguration configuration;
		final ModID configModID;
		final ModID rocketModID;
		final long stageMask;

		/** Overall body length and max radius for the Hoerner form factor. */
		final double frictionLength;
		final double frictionMaxR;
		final double coreBodyTubeLength;
		final double referenceBodyRadius;
		/** Fraction of the slender-body pressure drag booked to each core cylinder. */
		final Map<RocketComponent, Double> slenderShares = new IdentityHashMap<>();
		/** Forward-facing step at the fore face, per component. */
		final Map<RocketComponent, StepFace> steps = new IdentityHashMap<>();
		/** Boundary-layer run from the front of the body chain to the fore face, per component. */
		final Map<RocketComponent, Double> boundaryLayerRuns = new IdentityHashMap<>();
		/** Exposed base per component. */
		final Map<RocketComponent, BaseGeometry> bases = new IdentityHashMap<>();
		/** Sum over fins of planform * fin-interference efficiency (all instances). */
		final double finCrossflowArea;
		/** Sum over body components of planform area (all instances). */
		final double bodyCrossflowArea;

		GeometryCache(FlightConfiguration configuration, long stageMask) {
			this.configuration = configuration;
			this.configModID = configuration.getModID();
			this.rocketModID = configuration.getRocket().getModID();
			this.stageMask = stageMask;

			InstanceMap imap = configuration.getActiveInstances();

			double maxR = 0;
			double minX = Double.MAX_VALUE;
			double maxX = 0;
			double finArea = 0;
			double bodyArea = 0;
			BaseGeometry plume = null;
			double aftMostX = -Double.MAX_VALUE;
			for (Map.Entry<RocketComponent, ArrayList<InstanceContext>> entry : imap.entrySet()) {
				RocketComponent c = entry.getKey();
				ArrayList<InstanceContext> contexts = entry.getValue();
				int instanceCount = contexts.size();

				if (c.isAerodynamic()) {
					if (c instanceof FinSet) {
						FinSet fin = (FinSet) c;
						int count = Math.min(fin.getFinCount(), FIN_CROSSFLOW_EFF.length - 1);
						// The fin set's instances are its individual fins (times any pod
						// multiplicity); the efficiency table is per fin set.
						finArea += fin.getPlanformArea() * FIN_CROSSFLOW_EFF[count]
								* instanceCount / fin.getFinCount();
					} else if (c instanceof SymmetricComponent) {
						bodyArea += ((SymmetricComponent) c).getComponentPlanformArea() * instanceCount;
					}
				}

				if (!(c instanceof SymmetricComponent)) {
					continue;
				}
				// The plume fills the base of the aft-most core body component. Track it
				// before the CD-override skip so that an overridden or closed-off aft end
				// leaves no plume base rather than moving the reduction to a forward step.
				boolean onAxis = isOnAxis(contexts);
				double aftX = c.getAxialOffset(AxialMethod.ABSOLUTE) + c.getLength();
				boolean newAftMost = onAxis && aftX > aftMostX + AFT_MOST_TOL;
				if (newAftMost) {
					aftMostX = aftX;
					plume = null;
				}
				boolean atAftMost = onAxis && Math.abs(aftX - aftMostX) <= AFT_MOST_TOL;

				if (c.isCDOverridden() || c.isCDOverriddenByAncestor()) {
					continue;
				}
				SymmetricComponent s = (SymmetricComponent) c;

				// Form-factor geometry (non-overridden body components).
				double componentMinX = c.getAxialOffset(AxialMethod.ABSOLUTE);
				minX = Math.min(minX, componentMinX);
				maxX = Math.max(maxX, componentMinX + c.getLength());
				maxR = Math.max(maxR, Math.max(s.getForeRadius(), s.getAftRadius()));

				// Forward-facing step at the fore face. Inherited from upstream: for a
				// zero-length expanding component SymmetricComponentCalc.calculatePressureCD
				// also charges stagnation drag on the same annulus, so that case is counted
				// twice. Kept for subsonic upstream parity.
				double stepForeRadius = s.getForeRadius();
				if (s.getLength() == 0) {
					stepForeRadius = Math.max(stepForeRadius, s.getAftRadius());
				}
				double prevRadius = 0;
				SymmetricComponent prevComponent = s.getPreviousSymmetricComponent();
				if (prevComponent != null && configuration.isComponentActive(prevComponent)) {
					prevRadius = prevComponent.getAftRadius();
				}
				double run = boundaryLayerRun(s, configuration);
				boundaryLayerRuns.put(c, run);
				if (prevRadius < stepForeRadius) {
					steps.put(c, new StepFace(prevRadius, stepForeRadius, run));
				}

				BaseGeometry bg = baseGeometry(s, contexts, imap, configuration);
				if (bg != null) {
					bases.put(c, bg);
					if (atAftMost && plume == null) {
						plume = bg;
					}
				}
			}
			if (plume != null) {
				plume.plumeBase = true;
			}

			if (maxR < 1e-9) maxR = 1e-9;
			this.frictionLength = maxX - minX + 0.0001;
			this.frictionMaxR = maxR;
			this.finCrossflowArea = finArea;
			this.bodyCrossflowArea = bodyArea;

			CoreStack stack = coreStack(configuration);
			this.coreBodyTubeLength = stack.bodyTubeLength;
			this.referenceBodyRadius = stack.maxRadius;
			double summed = stack.cylinderLengthTotal;
			if (summed > MathUtil.EPSILON) {
				for (Map.Entry<RocketComponent, Double> e : stack.cylinderLengths.entrySet()) {
					slenderShares.put(e.getKey(), e.getValue() / summed);
				}
			}
		}
	}

	/** Forward-facing step annulus between the radius ahead of a component and its fore radius. */
	private record StepFace(double innerRadius, double outerRadius, double run) {
		double area() {
			return Math.PI * (pow2(outerRadius) - pow2(innerRadius));
		}
	}

	/**
	 * Boundary-layer run length to the fore face of {@code s}: the distance from the front
	 * of the active chain of symmetric components it belongs to (the nose of the flying
	 * stack, or of a pod).
	 */
	private static double boundaryLayerRun(SymmetricComponent s, FlightConfiguration configuration) {
		SymmetricComponent first = s;
		SymmetricComponent prev = s.getPreviousSymmetricComponent();
		for (int i = 0; prev != null && configuration.isComponentActive(prev) && i < 256; i++) {
			first = prev;
			prev = prev.getPreviousSymmetricComponent();
		}
		return Math.max(0.0, s.getAxialOffset(AxialMethod.ABSOLUTE) - first.getAxialOffset(AxialMethod.ABSOLUTE));
	}

	/** Strips across the boundary layer in {@link #boundaryLayerImmersedCd}. */
	private static final int IMMERSION_STRIPS = 24;
	/**
	 * Mach band over which the boundary-layer immersion of shoulders and steps is phased in.
	 * Below it their drag is upstream OpenRocket's subsonic and transonic correlation (TR-R-100
	 * nose data, stagnation pressure on steps), fitted to bodies that carried their own
	 * boundary layers; above it the drag is inviscid theory (Taylor-Maccoll, Rayleigh pitot),
	 * which has none. It is the band in which SymmetricComponentCalc hands its pressure-drag
	 * curve over from the empirical data to theory.
	 */
	private static final double IMMERSION_BLEND_LOW = 1.3;
	private static final double IMMERSION_BLEND_HIGH = 1.5;

	/**
	 * Drag coefficient of a forward-facing face (step, shoulder or flare annulus between
	 * {@code innerRadius} and {@code outerRadius}) at the end of a boundary-layer run, on
	 * the annulus area and the edge dynamic pressure: {@code cd} at the edge conditions,
	 * with the inviscid supersonic value replaced by its boundary-layer immersed value
	 * ({@link #boundaryLayerImmersedCd}) through {@link #IMMERSION_BLEND_LOW} to
	 * {@link #IMMERSION_BLEND_HIGH}.
	 *
	 * @param cd               drag coefficient of the face versus (Mach, static temperature)
	 * @param innerRadius      radius of the body ahead of the face (m)
	 * @param outerRadius      outer radius of the face (m)
	 * @param run              boundary-layer run from the front of the body to the face (m)
	 * @param edgeMach         Mach number ahead of the face
	 * @param edgeTemperature  static temperature ahead of the face (K)
	 * @param conditions       flight conditions
	 * @return drag coefficient on the annulus area, edge dynamic pressure
	 */
	public static double immersedFaceCD(DoubleBinaryOperator cd, double innerRadius, double outerRadius,
			double run, double edgeMach, double edgeTemperature, FlightConditions conditions) {
		double cdEdge = cd.applyAsDouble(edgeMach, edgeTemperature);
		double w = smoothstep((edgeMach - IMMERSION_BLEND_LOW) / (IMMERSION_BLEND_HIGH - IMMERSION_BLEND_LOW));
		if (w <= 0) {
			return cdEdge;
		}
		double delta = turbulentBoundaryLayerThickness(run, edgeMach, edgeTemperature, conditions);
		double immersed = boundaryLayerImmersedCd(cd, innerRadius, outerRadius, delta, edgeMach, edgeTemperature);
		return cdEdge + w * (immersed - cdEdge);
	}

	/**
	 * Thickness of the turbulent boundary layer at a run length x from the front of the
	 * body: delta = theta / (theta/delta), with the flat-plate momentum thickness
	 * theta = C_F x / 2 (von Karman momentum integral) from the Van Driest II average
	 * C_F used for skin friction, and theta/delta of the profile of
	 * {@link #boundaryLayerImmersedCd}.
	 *
	 * @param run              run length from the front of the body (m)
	 * @param edgeMach         Mach number at the boundary-layer edge
	 * @param edgeTemperature  static temperature at the edge (K)
	 * @param conditions       flight conditions (free-stream velocity and viscosity)
	 * @return boundary-layer thickness (m), 0 for a vanishing run
	 */
	public static double turbulentBoundaryLayerThickness(double run, double edgeMach, double edgeTemperature,
			FlightConditions conditions) {
		double nu = conditions.getAtmosphericConditions().getKinematicViscosity();
		double velocity = conditions.getVelocity();
		if (!(run > 0) || !(nu > 0) || !(velocity > 0)) {
			return 0;
		}
		double reX = velocity * run / nu;
		if (reX < 1.0e3) {
			return 0;
		}
		double theta = 0.5 * vanDriestIICf(edgeMach, reX, edgeTemperature) * run;
		return theta / momentumThicknessRatio(edgeMach);
	}

	/**
	 * theta/delta of the 1/7-power turbulent profile u/u_e = (y/delta)^(1/7) with the
	 * Crocco-Busemann adiabatic-wall temperature T/T_e = 1 + r (gamma-1)/2 M_e^2 (1 - (u/u_e)^2)
	 * (White, "Viscous Fluid Flow", 3rd ed., Sec. 7-3); 7/72 at M_e = 0.
	 */
	static double momentumThicknessRatio(double edgeMach) {
		double k = vd2Recovery() * (AtmosphericConditions.GAMMA - 1.0) / 2.0 * edgeMach * edgeMach;
		int n = 4 * IMMERSION_STRIPS;
		double sum = 0;
		for (int i = 0; i < n; i++) {
			double u = (i + 0.5) / n;
			double rhoRatio = 1.0 / (1.0 + k * (1.0 - u * u));
			sum += rhoRatio * u * (1.0 - u) * 7.0 * Math.pow(u, 6) / n;
		}
		return sum;
	}

	/**
	 * Pressure-drag coefficient of an annulus (a forward-facing step face, shoulder or
	 * flare between {@code innerRadius} and {@code outerRadius}) that rises into the
	 * boundary layer of the body ahead of it, referenced to the annulus area and the
	 * edge dynamic pressure.
	 * <p>
	 * A protuberance lower than the boundary layer feels the dynamic pressure of the
	 * boundary-layer flow over its height, not that of the outer flow (Hoerner, "Fluid-Dynamic
	 * Drag", 1965, p. 5-6, Eq. 9, and the supersonic step data of p. 20-14, Figs. 34-35).
	 * Each strip at height y is charged {@code cd} at the local Mach number of the profile
	 * (1/7-power velocity, Crocco-Busemann temperature, constant static pressure) times the
	 * local-to-edge dynamic pressure ratio (M/M_e)^2; above the boundary layer the edge value
	 * applies, so a face much taller than delta keeps its inviscid drag.
	 *
	 * @param cd               drag coefficient of the face versus (Mach, static temperature),
	 *                         for uniform inflow
	 * @param innerRadius      radius of the body ahead of the face (m)
	 * @param outerRadius      outer radius of the face (m)
	 * @param delta            boundary-layer thickness at the face (m)
	 * @param edgeMach         Mach number at the boundary-layer edge
	 * @param edgeTemperature  static temperature at the edge (K)
	 * @return drag coefficient on the annulus area, edge dynamic pressure
	 */
	public static double boundaryLayerImmersedCd(DoubleBinaryOperator cd, double innerRadius, double outerRadius,
			double delta, double edgeMach, double edgeTemperature) {
		double cdEdge = cd.applyAsDouble(edgeMach, edgeTemperature);
		double height = outerRadius - innerRadius;
		double area = pow2(outerRadius) - pow2(innerRadius);
		if (!(delta > 0) || height <= 0 || area <= 0) {
			return cdEdge;
		}
		double k = vd2Recovery() * (AtmosphericConditions.GAMMA - 1.0) / 2.0 * edgeMach * edgeMach;
		double uTop = Math.min(1.0, Math.pow(height / delta, 1.0 / 7.0));
		double du = uTop / IMMERSION_STRIPS;
		double sum = 0;
		for (int i = 0; i < IMMERSION_STRIPS; i++) {
			double u = (i + 0.5) * du;
			double temperatureRatio = 1.0 + k * (1.0 - u * u);
			double qRatio = u * u / temperatureRatio;
			double mach = edgeMach * u / Math.sqrt(temperatureRatio);
			double y = delta * Math.pow(u, 7);
			double dy = 7.0 * delta * Math.pow(u, 6) * du;
			sum += qRatio * cd.applyAsDouble(mach, edgeTemperature * temperatureRatio)
					* 2.0 * (innerRadius + y) * dy;
		}
		double yTop = Math.min(height, delta);
		sum += cdEdge * (pow2(outerRadius) - pow2(innerRadius + yTop));
		return sum / area;
	}

	/** Axial tolerance (m) for components sharing the aft-most station. */
	private static final double AFT_MOST_TOL = 1e-6;

	private static boolean isOnAxis(ArrayList<InstanceContext> contexts) {
		CoordinateIF loc = contexts.isEmpty() ? null : contexts.get(0).getLocation();
		return loc != null && Math.abs(loc.getY()) <= AXIS_TOL && Math.abs(loc.getZ()) <= AXIS_TOL;
	}

	/**
	 * Exposed base of {@code s}, or null when the next component covers it.
	 */
	private static BaseGeometry baseGeometry(SymmetricComponent s, ArrayList<InstanceContext> contexts,
			InstanceMap imap, FlightConfiguration configuration) {
		double aftRadius = s.getAftRadius();
		if (s.getLength() == 0) {
			aftRadius = Math.max(s.getForeRadius(), aftRadius);
		}

		SymmetricComponent nextComponent = s.getNextSymmetricComponent();
		double nextRadius;
		if ((nextComponent != null) && configuration.isComponentActive(nextComponent)) {
			nextRadius = nextComponent.getForeRadius();
		} else {
			nextRadius = 0.0;
		}

		// SymmetricComponent.getNextSymmetricComponent() does not traverse into
		// PodSets whose children abut this component at its aft face (only
		// flush-with-front pods are detected). Rockets that place the fin can
		// or boat-tail in an aft-abutting coaxial PodSet (e.g. DontDebate,
		// Qu8k) therefore end up charging a full phantom base on the parent
		// body tube AND another base on the pod-hosted tube — roughly doubling
		// the supersonic base drag. Patch that up here by searching the active
		// instance map for any coaxial SymmetricComponent whose fore face sits
		// at this component's aft X.
		if (nextRadius < aftRadius) {
			double abuttingRadius = findAbuttingDownstreamRadius(s, contexts, imap, configuration);
			if (abuttingRadius > nextRadius) {
				nextRadius = abuttingRadius;
			}
		}

		if (nextRadius >= aftRadius) {
			return null;
		}

		BaseGeometry bg = new BaseGeometry();
		bg.area = Math.PI * (pow2(aftRadius) - pow2(nextRadius));
		// One boattail model for both topologies: Viswanath on the boattail's own
		// base, and on a short component behind it with a proximity fade that is 1
		// at zero length, so a vanishing tail tube leaves the base drag unchanged.
		bg.viswanathFactor = calculateViswanathBoattailFactor(s, 0.0);
		bg.boattailProximity = boattailProximity(s);
		if (bg.boattailProximity > 0) {
			bg.boattail = isReducingTransition(s) ? s : s.getPreviousSymmetricComponent();
		}
		bg.finned = finnedBaseGeometry(s, contexts, imap);
		bg.xBase = computeBaseStationX(s, contexts);
		bg.diskArea = Math.PI * pow2(aftRadius);
		collectForebody(bg, s, contexts, imap);
		return bg;
	}

	private double calculateOverrideCD(FlightConfiguration configuration,
			Map<RocketComponent, AerodynamicForces> componentForces,
			Map<RocketComponent, AerodynamicForces> assemblyForces) {
		ensureCalcMap(configuration);

		double total = 0;
		InstanceMap imap = configuration.getActiveInstances();
		for (Map.Entry<RocketComponent, ArrayList<InstanceContext>> entry : imap.entrySet()) {
			RocketComponent c = entry.getKey();
			int instanceCount = entry.getValue().size();

			if (!c.isAerodynamic() && !(c instanceof ComponentAssembly)) {
				continue;
			}

			if (c.isCDOverridden() && !c.isCDOverriddenByAncestor()) {
				double cd = instanceCount * c.getOverrideCD();
				Map<RocketComponent, AerodynamicForces> targetMap = (c instanceof ComponentAssembly) ? assemblyForces
						: componentForces;
				AerodynamicForces f = targetMap != null ? targetMap.get(c) : null;
				if (f != null) {
					f.setOverrideCD(cd);
				}
				total += cd;
			}
		}

		return total;
	}

	private double calculateAxialCD(FlightConditions conditions, double cd) {
		double aoa = MathUtil.clamp(conditions.getAOA(), 0, Math.PI);
		double mul;

		if (aoa > Math.PI / 2) {
			aoa = Math.PI - aoa;
		}
		if (aoa < 17 * Math.PI / 180) {
			mul = PolyInterpolator.eval(aoa, axialDragPoly1);
		} else {
			mul = PolyInterpolator.eval(aoa, axialDragPoly2);
		}

		if (conditions.getAOA() < Math.PI / 2) {
			return mul * cd;
		}
		return -mul * cd;
	}

	/**
	 * Compute the crossflow normal force coefficient for the full rocket at the
	 * current angle of attack. This models the bluff-body drag that arises when
	 * the rocket's side profile is exposed to the airflow at high AoA.
	 * <p>
	 * Uses the same drag coefficients as {@code BasicTumbleStepper} (1.42 for fins,
	 * Jorgensen Cd_c for body tubes) applied to component planform areas, scaled
	 * by sin²(alpha) to account for the crossflow velocity component.
	 * <p>
	 * At low AoA this value is small and the existing Barrowman CN dominates.
	 * At high AoA (post-stall / tumbling) this value exceeds the Barrowman CN
	 * and provides the dominant deceleration force through the normal force
	 * channel in the RK4 stepper.
	 *
	 * @param configuration current flight configuration
	 * @param conditions    current flight conditions (Mach, AoA, etc.)
	 * @return crossflow normal force coefficient (always non-negative)
	 */
	private double computeCrossflowCN(FlightConfiguration configuration, FlightConditions conditions) {
		double alpha = conditions.getAOA();
		double sinAlpha = Math.sin(alpha);
		if (Math.abs(sinAlpha) < 1e-6) {
			return 0;
		}

		double crossflowMach = conditions.getMach() * Math.abs(sinAlpha);
		double bodyCd = SymmetricComponentCalc.getCrossflowDragCoefficient(crossflowMach);

		// Areas summed over every fin and every component instance (pods, boosters).
		GeometryCache geom = geometry(configuration);
		double finCDArea = CROSSFLOW_FIN_CD * geom.finCrossflowArea;
		double bodyCDArea = bodyCd * geom.bodyCrossflowArea;

		double refArea = conditions.getRefArea();
		if (refArea < 1e-9) {
			return 0;
		}
		return (finCDArea + bodyCDArea) / refArea * sinAlpha * sinAlpha;
	}

	/**
	 * Stagnation drag coefficient of a forward-facing blunt face.
	 * <p>
	 * The bracket is the stagnation pressure coefficient Cp_max: the isentropic
	 * (p0 - p)/q series subsonically, and a fit to the Rayleigh pitot (normal-shock
	 * total pressure) Cp_max supersonically, which tends to 1.839 for gamma = 1.4.
	 * The 0.85 factor is Hoerner's ratio of disk drag to stagnation pressure
	 * ("Fluid-Dynamic Drag" Ch. 3 and 16).
	 *
	 * @param m Mach number
	 * @return stagnation drag coefficient referenced to the face area
	 */
	public static double calculateStagnationCD(double m) {
		double pressure;
		if (m <= 1) {
			pressure = 1 + pow2(m) / 4 + pow2(pow2(m)) / 40;
		} else {
			pressure = 1.84 - 0.76 / pow2(m) + 0.166 / pow2(pow2(m)) + 0.035 / pow2(m * m * m);
		}
		return 0.85 * pressure;
	}

	/**
	 * Calculates the base drag coefficient for a cylindrical afterbody.
	 * <p>
	 * Uses the subsonic correlation (0.12 + 0.13*M²) up to M 0.85, a C1-continuous polynomial through the
	 * transonic region (M 0.85-1.5, peak near M 1.05) and above it the base pressure
	 * p_b / p = exp(-0.4016 (M - 0.6498)), fitted to the 33 measured points at M 1.45 and above of Love, NACA
	 * RM L53C02 Fig. 21 (paper/data/csv/love_rm_l53c02_fig21_points.csv). It decays to vacuum pressure, so the
	 * coefficient stays below the limit 2 / (gamma M²). With {@link AblationConfig#exponentialBasePressure}
	 * off, the Devan-Ashwood correlation 0.064 + 0.186/M² is used, which exceeds that limit above M 4.4.
	 * <p>
	 * The returned coefficient is referenced to the base area and must be scaled
	 * by (base area / reference area) for each component.
	 * <p>
	 * References: Love (1953) NACA RM L53C02; Devan &amp; Ashwood (1961) NASA TN D-721; Hoerner "Fluid-Dynamic
	 * Drag" (1965) Ch. 3; USAF DATCOM Section 4.6.3.2.  Transonic plateau
	 * (M 1.05-1.50) anchored against Hart NACA RM L52E06 (1952, free-flight
	 * finless, sting-free) — see paper/data/csv/naca_rm_l52e06_base_drag.csv.
	 *
	 * @param m Mach number
	 * @return base drag coefficient (referenced to base area)
	 */
	public static double calculateBaseCD(double m) {
		if (m <= BASE_BLEND_LOW) {
			return 0.12 + 0.13 * m * m;
		}
		// Devan-Ashwood A intercept: model-sensitivity knob (AblationConfig); 0.064 in
		// production, any other value raises Warning.ABLATION_ACTIVE. The transonic
		// polynomial is rebuilt from the same A so the curve stays continuous at
		// BASE_BLEND_HIGH.
		double a = AblationConfig.baseDragAOverride;
		if (m >= BASE_BLEND_HIGH) {
			return supersonicBaseCD(m, a, AblationConfig.exponentialBasePressure);
		}
		return PolyInterpolator.eval(m, baseDragTransonicPoly(a));
	}

	/**
	 * Calculate base drag coefficient using the pure Devan-Ashwood correlation.
	 * <p>
	 * Previously applied a Lamb-Oberkampf (1995) Reynolds-number correction at M > 1.3,
	 * but that correction was D-level (zero external data points in the repo) and reduced
	 * base drag by up to 7.7% for high-Re vehicles (e.g. Kinsel at Re_D=9.1e6), worsening
	 * trajectory agreement. The Devan-Ashwood correlation was validated against NACA TN 3393
	 * without Re correction (A-level, MAPE 15.9%), so the uncorrected form is the validated
	 * baseline.
	 * <p>
	 * The two-argument signature is retained for API compatibility.
	 *
	 * @param m Mach number
	 * @param conditions flight conditions (unused after Re correction removal)
	 * @return base drag coefficient (pure Devan-Ashwood / transonic polynomial)
	 */
	public static double calculateBaseCD(double m, FlightConditions conditions) {
		return calculateBaseCD(m);
	}

	/**
	 * Calculate the Viswanath (1996) boattail correction factor for base drag.
	 * <p>
	 * A boattail (reducing transition) energizes the near wake and raises base
	 * pressure. Shape of the correlation (Viswanath, P.R., "Flow management
	 * techniques for base and afterbody drag reduction", Prog. Aerospace Sci. 32,
	 * 1996, and the boattail base-pressure data reviewed there):
	 * <ul>
	 *   <li>no effect at zero boattail angle, a maximum near 8° and a decay at
	 *       steeper angles where the boattail flow separates;</li>
	 *   <li>growing with boattail length l_b/D and saturating at about one caliber;</li>
	 *   <li>at most about 50% base drag reduction.</li>
	 * </ul>
	 * <pre>
	 *   eta = 1 - A * f(theta) * h(l_b/D) * p
	 *   f   = (theta/theta_opt) exp(1 - theta/theta_opt)
	 *   h   = 1 - exp(-(l_b/D) / 0.5)
	 * </pre>
	 * The factor only applies when the boattail is adjacent to the base: either
	 * {@code s} itself, or its immediate predecessor with {@code s} at most about
	 * one base caliber long (p fades from 1 at 1 caliber to 0 at 2 calibers). A
	 * reducer far upstream of the base (for example a payload section wider than
	 * the booster) therefore has no effect. The factor is geometric only; the
	 * {@code mach} argument is retained for API compatibility.
	 *
	 * @param s the symmetric component at whose aft end base drag acts
	 * @param mach freestream Mach number (unused)
	 * @return boattail factor in (0, 1]; 1.0 means no correction
	 */
	static double calculateViswanathBoattailFactor(SymmetricComponent s, double mach) {
		double proximity = boattailProximity(s);
		if (proximity <= 0.0) {
			return 1.0;
		}
		SymmetricComponent boattail = isReducingTransition(s) ? s : s.getPreviousSymmetricComponent();

		double foreDiameter = 2.0 * boattail.getForeRadius();
		double deltaR = boattail.getForeRadius() - boattail.getAftRadius();
		double thetaRatio = Math.toDegrees(Math.atan2(deltaR, boattail.getLength())) / VISWANATH_OPT_ANGLE_DEG;
		double angleShape = thetaRatio * Math.exp(1.0 - thetaRatio);
		double lengthShape = 1.0 - Math.exp(-(boattail.getLength() / foreDiameter) / VISWANATH_LENGTH_SCALE);

		double eta = 1.0 - VISWANATH_MAX_REDUCTION * angleShape * lengthShape * proximity;
		return MathUtil.clamp(eta, 0.0, 1.0);
	}

	/**
	 * Share of a boattail's effect felt by the base of {@code s}: 1 when {@code s} is the boattail or a
	 * component up to 1 base caliber long behind it, fading to 0 at 2 calibers; 0 without a boattail.
	 */
	private static double boattailProximity(SymmetricComponent s) {
		if (isReducingTransition(s)) {
			return 1.0;
		}
		if (!isReducingTransition(s.getPreviousSymmetricComponent())) {
			return 0.0;
		}
		double baseDiameter = 2.0 * Math.max(s.getAftRadius(), s.getForeRadius());
		if (baseDiameter < MathUtil.EPSILON) {
			return 0.0;
		}
		double calibers = s.getLength() / baseDiameter;
		return 1.0 - smoothstep((calibers - VISWANATH_FULL_CALIBERS) / (VISWANATH_ZERO_CALIBERS - VISWANATH_FULL_CALIBERS));
	}

	/** A transition that narrows toward its aft end. */
	private static boolean isReducingTransition(SymmetricComponent s) {
		return s instanceof Transition && s.getAftRadius() < s.getForeRadius() && s.getLength() > 0;
	}

	/** Viswanath (1996): largest fractional base drag reduction from a boattail. */
	private static final double VISWANATH_MAX_REDUCTION = 0.5;
	/** Viswanath (1996): boattail half-angle of maximum base-pressure recovery (deg). */
	private static final double VISWANATH_OPT_ANGLE_DEG = 8.0;
	/** Boattail length scale (calibers) over which the effect saturates. */
	private static final double VISWANATH_LENGTH_SCALE = 0.5;
	/** Base-component length (calibers) up to which the boattail fully acts on the base. */
	private static final double VISWANATH_FULL_CALIBERS = 1.0;
	/** Base-component length (calibers) beyond which the boattail no longer acts on the base. */
	private static final double VISWANATH_ZERO_CALIBERS = 2.0;

	/**
	 * Default power-on retained base drag fraction when the nozzle size is
	 * unknown: the correlation at {@link #DEFAULT_NOZZLE_AREA_RATIO}.
	 */
	static final double DEFAULT_POWER_ON_FACTOR = powerOnBaseDragFactor(DEFAULT_NOZZLE_AREA_RATIO);

	private static double smoothstep(double t) {
		t = MathUtil.clamp(t, 0.0, 1.0);
		return t * t * (3.0 - 2.0 * t);
	}

	/**
	 * Compute the multiplier on the plume-filled (aft-most core) base drag.
	 * <p>
	 * Contract with the simulation: {@code getThrustLevel()} is in [0, 1], 1 while
	 * the motor burns and ramping down over the tail-off, 0 otherwise.
	 * {@code getNozzleAreaRatio()} is the total nozzle exit area over the aft
	 * base area of the aft-most body component, NaN when unknown (then
	 * {@link #DEFAULT_NOZZLE_AREA_RATIO} is assumed).
	 *
	 * @param conditions flight conditions with thrust level and nozzle area ratio
	 * @return base drag multiplier in [0, 1]; 1 when unpowered
	 */
	static double computePowerOnBaseDragMultiplier(FlightConditions conditions) {
		double thrustLevel = MathUtil.clamp(conditions.getThrustLevel(), 0.0, 1.0);
		if (!(thrustLevel > 0)) {
			return 1.0;
		}

		double nozzleAR = conditions.getNozzleAreaRatio();
		double kBase = Double.isNaN(nozzleAR) ? DEFAULT_POWER_ON_FACTOR : powerOnBaseDragFactor(nozzleAR);
		return 1.0 - thrustLevel * (1.0 - kBase);
	}

	/**
	 * Power-on base drag retention factor (Phase 6b).
	 * <p>
	 * During burn the exhaust plume fills part of the base region and raises the
	 * base pressure. Piecewise-linear fit to the trend of Brazzel &amp; Henderson
	 * (AGARD CP-10, 1966) and Dempsey (1976) power-on base pressure data
	 * (Hoerner "Fluid-Dynamic Drag" Ch. 3).
	 *
	 * @param areaRatio nozzle exit area / base area (A_e / A_b), clamped to [0, 1]
	 * @return retained base drag fraction k_base in [0, 1] (0 = no base drag)
	 */
	public static double powerOnBaseDragFactor(double areaRatio) {
		double ar = MathUtil.clamp(areaRatio, 0.0, 1.0);
		if (ar >= 0.8) return 0.0;
		if (ar >= 0.4) return 0.2 * (0.8 - ar) / 0.4;
		if (ar >= 0.1) return 0.2 + 0.6 * (0.4 - ar) / 0.3;
		return 0.8 + 0.2 * (0.1 - ar) / 0.1;
	}

	private void ensureCalcMap(FlightConfiguration configuration) {
		if (calcMap == null) {
			buildCalcMap(configuration);
		}
	}

	/**
	 * Phase 8c: Compute boundary layer transition Reynolds number.
	 * Michel criterion with compressibility correction.
	 */
	public static double transitionReynoldsNumber(double mach) {
		return 3.0e6 / (1.0 + 0.045 * mach * mach);
	}

	/**
	 * Phase 8c: Compute laminar fraction of total wetted length.
	 */
	public static double laminarFraction(double mach, double totalLength,
										  double velocity, double kinematicViscosity) {
		if (totalLength <= 0 || velocity <= 0 || kinematicViscosity <= 0) return 0;
		double Re_tr = transitionReynoldsNumber(mach);
		double x_tr = Re_tr * kinematicViscosity / velocity;
		return Math.min(x_tr / totalLength, 1.0);
	}

	private void buildCalcMap(FlightConfiguration configuration) {
		// Built into a local map and published only when complete: a component calculator that
		// throws while constructing must not leave a partial map behind for the next call.
		Map<RocketComponent, RocketComponentCalc> map = new HashMap<>();

		for (RocketComponent comp : configuration.getAllComponents()) {
			if (!comp.isAerodynamic() && !(comp instanceof ComponentAssembly)) {
				continue;
			}

			RocketComponentCalc calcObj = (RocketComponentCalc) Reflection.construct(
					BARROWMAN_PACKAGE,
					comp,
					BARROWMAN_SUFFIX,
					comp);

			map.put(comp, calcObj);
		}
		calcMap = map;
	}
}
