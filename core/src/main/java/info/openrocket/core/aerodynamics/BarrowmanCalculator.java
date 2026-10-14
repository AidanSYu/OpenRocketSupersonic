package info.openrocket.core.aerodynamics;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.Map;

import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

import info.openrocket.core.logging.Warning;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.ComponentAssembly;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.InstanceContext;
import info.openrocket.core.rocketcomponent.InstanceMap;
import info.openrocket.core.rocketcomponent.LaunchLug;
import info.openrocket.core.rocketcomponent.RailButton;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.SymmetricComponent;
import info.openrocket.core.rocketcomponent.TubeFinSet;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.CoordinateIF;
import info.openrocket.core.util.MathUtil;
import info.openrocket.core.util.ModID;

/**
 * An aerodynamic calculator that uses the extended Barrowman method by delegating
 * stability and drag calculations to dedicated calculators.
 */
public class BarrowmanCalculator extends AbstractAerodynamicCalculator {
	private static final Logger logger = LoggerFactory.getLogger(BarrowmanCalculator.class);

	private final StabilityCalculator stabilityCalculator;
	private final DragCalculator dragCalculator;
	private int nanWarningCount = 0;

	/** Shock geometries of this calculator's rocket, reused across evaluations. */
	private final ShockGeometry.Cache shockGeometryCache = new ShockGeometry.Cache();

	public BarrowmanCalculator() {
		this(new BarrowmanStabilityCalculator(), new BarrowmanDragCalculator());
	}

	public BarrowmanCalculator(StabilityCalculator stabilityCalculator, DragCalculator dragCalculator) {
		if (stabilityCalculator == null || dragCalculator == null) {
			throw new IllegalArgumentException("Calculators must not be null");
		}
		this.stabilityCalculator = stabilityCalculator;
		this.dragCalculator = dragCalculator;
	}

	@Override
	public BarrowmanCalculator newInstance() {
		return new BarrowmanCalculator(stabilityCalculator.newInstance(), dragCalculator.newInstance());
	}

	@Override
	public double getStallAngle() {
		return stabilityCalculator.getStallAngle();
	}

	@Override
	public CoordinateIF getCP(FlightConfiguration configuration, FlightConditions conditions,
							  WarningSet warnings) {
		checkCache(configuration);
		WarningSet actualWarnings = (warnings != null) ? warnings : ignoreWarningSet;
		// The CP depends on the local flow at the fins, so the shock geometry must be
		// that of these conditions, not whatever an earlier evaluation left behind.
		prepareShockGeometry(configuration, conditions);
		return stabilityCalculator.getCP(configuration, conditions, actualWarnings);
	}

	/**
	 * Hand the stability calculator the shock geometry for the given conditions.
	 */
	private void prepareShockGeometry(FlightConfiguration configuration, FlightConditions conditions) {
		if (stabilityCalculator instanceof BarrowmanStabilityCalculator) {
			ShockGeometry shockGeometry = shockGeometryCache.get(configuration, conditions);
			((BarrowmanStabilityCalculator) stabilityCalculator).setShockGeometry(shockGeometry);
		}
	}

	/**
	 * Flag results computed while a model-sensitivity knob of {@link AblationConfig}
	 * is away from its production default, so they can never silently alter a user's
	 * results.
	 */
	private static void checkAblationConfig(WarningSet warnings) {
		if (AblationConfig.anyActive()) {
			warnings.add(Warning.ABLATION_ACTIVE);
		}
	}

	@Override
	public Map<RocketComponent, AerodynamicForces> getForceAnalysis(FlightConfiguration configuration,
			FlightConditions conditions, WarningSet warnings) {
		checkCache(configuration);

		WarningSet actualWarnings = (warnings != null) ? warnings : ignoreWarningSet;
		checkAblationConfig(actualWarnings);

		// Shock geometry for these conditions (Phase 3b)
		prepareShockGeometry(configuration, conditions);

		StabilityForceBreakdown breakdown = stabilityCalculator.getForceAnalysis(configuration, conditions,
				actualWarnings);

		Map<RocketComponent, AerodynamicForces> eachMap = breakdown.getComponentForces();
		Map<RocketComponent, AerodynamicForces> assemblyMap = breakdown.getAssemblyForces();

		AerodynamicForces rocketForces = assemblyMap.get(configuration.getRocket());
		dragCalculator.calculateDrag(configuration, conditions, eachMap, assemblyMap, rocketForces, actualWarnings);

		InstanceMap instMap = configuration.getActiveInstances();
		Map<RocketComponent, AerodynamicForces> finalMap = new LinkedHashMap<>();
		for (RocketComponent comp : instMap.keysInOrder()) {
			AerodynamicForces forces;
			if (comp instanceof ComponentAssembly) {
				forces = assemblyMap.get(comp);
			} else if (comp.isAerodynamic()) {
				forces = eachMap.get(comp);
			} else {
				continue;
			}

			// ComponentAssembly entries (PodSet, stages) get their CN/CM from the
			// stability pass but never have drag fields written by the drag calc,
			// so baseCD/pressureCD/frictionCD default to NaN. Zero them silently
			// instead of logging — real NaN on an aerodynamic component should
			// stand out, not be drowned out by a per-assembly false positive.
			boolean isAssembly = comp instanceof ComponentAssembly;

			boolean hasNaN = false;
			if (forces.getCP().isNaN()) {
				forces.setCP(Coordinate.ZERO);
				if (!isAssembly) hasNaN = true;
			}
			if (!Double.isFinite(forces.getBaseCD())) {
				forces.setBaseCD(0);
				if (!isAssembly) hasNaN = true;
			}
			if (!Double.isFinite(forces.getPressureCD())) {
				forces.setPressureCD(0);
				if (!isAssembly) hasNaN = true;
			}
			if (!Double.isFinite(forces.getFrictionCD())) {
				forces.setFrictionCD(0);
				if (!isAssembly) hasNaN = true;
			}
			if (!Double.isFinite(forces.getOverrideCD())) {
				forces.setOverrideCD(0);
				if (!isAssembly) hasNaN = true;
			}
			if (hasNaN && nanWarningCount < 5) {
				logger.warn("Non-finite aero coefficients for component {} (further warnings suppressed)", comp);
				nanWarningCount++;
			}

			double cd = forces.getBaseCD() + forces.getPressureCD() + forces.getFrictionCD() + forces.getOverrideCD();
			forces.setCD(cd);
			forces.setCDaxial(dragCalculator.toAxialDrag(conditions, cd));

			finalMap.put(comp, forces);
		}

		return finalMap;
	}

	/**
	 * {@link #getForceAnalysis} without the drag pass: the drag calculation only writes the
	 * drag fields of the components (and the rocket's total CN/Cm, an assembly entry), so
	 * the components' non-axial values, CPs included, are exactly those getForceAnalysis
	 * returns. The simulation stores the per-component CPs every step, for which the drag
	 * pass was the larger part of the cost.
	 */
	@Override
	public Map<RocketComponent, AerodynamicForces> getNonAxialForceAnalysis(FlightConfiguration configuration,
			FlightConditions conditions, WarningSet warnings) {
		checkCache(configuration);

		WarningSet actualWarnings = (warnings != null) ? warnings : ignoreWarningSet;
		checkAblationConfig(actualWarnings);

		prepareShockGeometry(configuration, conditions);

		// A caller that discards the warnings may take the component forces of the last
		// evaluation at these exact inputs (the simulation's data store, right after the step's
		// first evaluation)
		StabilityForceBreakdown breakdown = warnings == null
				&& stabilityCalculator instanceof BarrowmanStabilityCalculator barrowman
						? barrowman.getForceAnalysisReusingLast(configuration, conditions, actualWarnings)
						: stabilityCalculator.getForceAnalysis(configuration, conditions, actualWarnings);

		Map<RocketComponent, AerodynamicForces> eachMap = breakdown.getComponentForces();
		Map<RocketComponent, AerodynamicForces> assemblyMap = breakdown.getAssemblyForces();

		// Same components, order and CP treatment as getForceAnalysis
		InstanceMap instMap = configuration.getActiveInstances();
		Map<RocketComponent, AerodynamicForces> finalMap = new LinkedHashMap<>();
		for (RocketComponent comp : instMap.keysInOrder()) {
			AerodynamicForces forces;
			if (comp instanceof ComponentAssembly) {
				forces = assemblyMap.get(comp);
			} else if (comp.isAerodynamic()) {
				forces = eachMap.get(comp);
			} else {
				continue;
			}
			if (forces.getCP().isNaN()) {
				forces.setCP(Coordinate.ZERO);
			}
			finalMap.put(comp, forces);
		}
		return finalMap;
	}

	@Override
	public AerodynamicForces getAerodynamicForces(FlightConfiguration configuration,
			FlightConditions conditions, WarningSet warnings) {
		checkCache(configuration);

		WarningSet actualWarnings = (warnings != null) ? warnings : ignoreWarningSet;
		checkAblationConfig(actualWarnings);

		// Shock geometry for these conditions (Phase 3b)
		prepareShockGeometry(configuration, conditions);

		AerodynamicForces total = stabilityCalculator.calculateNonAxialForces(configuration, conditions, actualWarnings);

		dragCalculator.calculateDrag(configuration, conditions, null, null, total, actualWarnings);

		// Sanitize aero coefficients: catch NaN, Infinity, and extreme values
		// that would cause the RK4 stepper to diverge. These can arise from
		// transonic singularities (e.g. division by beta near M=1).
		sanitizeForces(total, conditions, sanitizerGeometry(configuration), actualWarnings);

		stabilityCalculator.calculateDampingMoments(configuration, conditions, total);
		// Both damping moments carry the sign of their rate. A positive pitch moment
		// accelerates positive pitch rate, so it is subtracted from Cm; the stepper
		// applies the yaw moment as -Cyaw about the yaw axis, so it is added to Cyaw.
		// (Subtracting it, as before, would have made yaw damping destabilising.)
		total.setCm(total.getCm() - total.getPitchDampingMoment());
		total.setCyaw(total.getCyaw() + total.getYawDampingMoment());

		// Phase 8d: Asymmetric vortex shedding at high AoA
		applyAsymmetricVortexShedding(conditions, total);

		// Phase 4e: the high-AoA advisories (Warning.HIGH_AOA, Warning.HIGH_AOA_VORTEX)
		// are raised by BasicEventSimulationEngine rather than here. This calculator is
		// invoked for every RK4 sub-step, including on the pad and under a deployed
		// parachute, and it cannot see tumbling/recovery/landed state -- so raising them
		// here fired them on every descent. The engine already inhibits its LargeAOA
		// warning on exactly those conditions; the advisories now share that gate.

		return total;
	}

	@Override
	public void checkGeometry(FlightConfiguration configuration, RocketComponent component, WarningSet warnings) {
		stabilityCalculator.checkGeometry(configuration, component, warnings);
	}

	@Override
	protected void voidAerodynamicCache() {
		super.voidAerodynamicCache();
		shockGeometryCache.clear();
		stabilityCalculator.voidAerodynamicCache();
		dragCalculator.voidAerodynamicCache();
	}

	@Override
	public ModID getModID() {
		return ModID.ZERO;
	}

	public static double calculateStagnationCD(double m) {
		return BarrowmanDragCalculator.calculateStagnationCD(m);
	}

	public static double calculateBaseCD(double m) {
		return BarrowmanDragCalculator.calculateBaseCD(m);
	}

	/**
	 * Maximum physically reasonable total drag coefficient in near-axial flow.
	 * A blunt body at Mach 10 has Cd ~ 2. With base + friction + wave drag,
	 * a total Cd above 10 is unphysical for a rocket at small angle of attack and
	 * indicates a numerical blow-up in one of the component calculations.
	 */
	private static final double MAX_REASONABLE_CD = 10.0;

	/**
	 * Growth of the drag ceiling with angle of attack.
	 * <p>
	 * Drag coefficients are referenced to the (small) frontal area, so the flat
	 * near-axial ceiling above is only valid while the body is aligned with the flow.
	 * As the rocket turns broadside the body presents its planform instead, and the
	 * crossflow contribution alone approaches Cd_c * (L/D) * sin^2(alpha) -- of order 20
	 * to 35 for a slender airframe, entirely physical. Clamping that back to 10 silently
	 * under-drags any rocket flying at large alpha (weathercocking, staging transients,
	 * tumbling) and raised a HIGH-priority "numerical singularity" warning on the stock
	 * "Parallel booster staging" example, which reaches alpha ~ 26 deg with Cd ~ 13.
	 * <p>
	 * The ceiling therefore scales as MAX_REASONABLE_CD * (1 + gain * sin^2(alpha)),
	 * giving 10 at alpha = 0 (so near-axial behaviour, and the validation corpus, are
	 * untouched) and 100 fully broadside -- still far below anything NaN propagation
	 * produces, so the guard keeps its actual job of catching numerical blow-ups.
	 */
	private static final double MAX_CD_AOA_GAIN = 9.0;

	/**
	 * Floor of the normal force ceiling (see {@link #MAX_SECTION_FORCE_COEFFICIENT} for the
	 * geometric ceiling that replaces it on slender or large-finned rockets).
	 */
	private static final double MAX_REASONABLE_CN = 100.0;

	/**
	 * Geometric ceiling on the force coefficients, per unit of the rocket's side
	 * (planform) area over its reference area.
	 * <p>
	 * A fixed CN ceiling of 100 is not a property of rockets: CN is referenced to the
	 * small frontal area, and broadside a body presents its whole planform. Jorgensen's
	 * crossflow term (NASA TR R-474) gives CN = eta Cd_c (A_plan / A_ref) at alpha = 90 deg,
	 * with Cd_c = 1.2 subsonic (Hoerner) to 1.8 transonic, and A_plan / A_ref = 4 (L/D) / pi
	 * for a cylinder: a fineness-64 airframe has CN of about 100 from the body alone, and
	 * fins, pods and tube fins add their own planform (seed 1000143 of the fuzz campaign:
	 * tube fins of six body radii, CN = 101 at 14 deg). The fixed ceiling clamped about a
	 * quarter of the campaign's random rockets broadside -- under-predicting the tumbling
	 * drag the ceiling was never meant to touch -- and raised a HIGH-priority "numerical
	 * singularity" warning on them.
	 * <p>
	 * No section of a body or fin produces a force coefficient on its own planform beyond
	 * about 2: a flat plate broadside has Cd 1.2-2.0 (Hoerner, "Fluid-Dynamic Drag" Ch. 3),
	 * a circular cylinder at most 2.1 transonically (Gowen &amp; Perkins, NACA TN 2960),
	 * the stagnation pressure coefficient never exceeds 1.84 supersonically, and the
	 * attached lift of a fin at stall is below 2 pi sin(20 deg) = 2.1 per fin area. Fin-body
	 * interference at most doubles a fin's lift (K_W(B) + K_B(W) &lt;= 2, NACA Report 1307),
	 * so no physical value exceeds about 4.3 A_side / A_ref. The ceiling is twice that,
	 * 8 A_side / A_ref, so that it only ever catches a numerical blow-up.
	 */
	private static final double MAX_SECTION_FORCE_COEFFICIENT = 8.0;

	/**
	 * Geometric ceiling on the zero-alpha drag, per unit of summed frontal area over the
	 * reference area: the stagnation pressure (Cp_max &lt;= 1.84) on every frontal face plus
	 * a vacuum base behind it (Cp &gt;= -2 / (gamma M^2), at most 1.43 above M 1, and about
	 * 0.5 on a subsonic blunt base), again with a factor of two in hand.
	 */
	private static final double MAX_FRONTAL_DRAG_COEFFICIENT = 2.0 * (1.84 + 1.43);

	/**
	 * Ceiling on the skin-friction coefficient over the wetted area: a laminar plate has
	 * Cf = 1.33 / sqrt(Re) (Blasius), 0.013 at Re = 10^4, and the flight simulations never
	 * reach a lower length Reynolds number at the Mach numbers where coefficients are
	 * reported; with the same factor of two.
	 */
	private static final double MAX_FRICTION_COEFFICIENT = 2.0 * 0.0133;

	/** Geometry of the active configuration that sets the sanitizer ceilings. */
	private static final class SanitizerGeometry {
		final FlightConfiguration configuration;
		final ModID configModID;
		final ModID rocketModID;
		final long stageMask;
		/** Summed planform (side) area of every aerodynamic component instance over A_ref. */
		final double sideAreaRatio;
		/** Summed frontal area of every aerodynamic component instance over A_ref. */
		final double frontalAreaRatio;
		/** Aerodynamic length over the reference length. */
		final double lengthRatio;

		SanitizerGeometry(FlightConfiguration configuration, long stageMask) {
			this.configuration = configuration;
			this.configModID = configuration.getModID();
			this.rocketModID = configuration.getRocket().getModID();
			this.stageMask = stageMask;

			double side = 0;
			double frontal = 0;
			for (Map.Entry<RocketComponent, ArrayList<InstanceContext>> e : configuration.getActiveInstances().entrySet()) {
				RocketComponent c = e.getKey();
				if (!c.isAerodynamic()) {
					continue;
				}
				int n = e.getValue().size();
				if (c instanceof SymmetricComponent) {
					SymmetricComponent s = (SymmetricComponent) c;
					side += n * s.getComponentPlanformArea();
					frontal += n * Math.PI * MathUtil.pow2(Math.max(s.getForeRadius(), s.getAftRadius()));
				} else if (c instanceof FinSet) {
					FinSet f = (FinSet) c;
					// The instances of a fin set are its individual fins
					side += n * f.getPlanformArea();
					frontal += n * f.getThickness() * f.getSpan();
				} else if (c instanceof TubeFinSet) {
					TubeFinSet t = (TubeFinSet) c;
					side += n * t.getLength() * 2 * t.getOuterRadius();
					frontal += n * Math.PI * MathUtil.pow2(t.getOuterRadius());
				} else if (c instanceof LaunchLug) {
					LaunchLug l = (LaunchLug) c;
					side += n * l.getLength() * 2 * l.getOuterRadius();
					frontal += n * Math.PI * MathUtil.pow2(l.getOuterRadius());
				} else if (c instanceof RailButton) {
					RailButton b = (RailButton) c;
					side += n * b.getTotalHeight() * b.getOuterDiameter();
					frontal += n * b.getTotalHeight() * b.getOuterDiameter();
				}
			}
			double refArea = configuration.getReferenceArea();
			double refLength = configuration.getReferenceLength();
			this.sideAreaRatio = refArea > 0 ? side / refArea : 0;
			this.frontalAreaRatio = refArea > 0 ? frontal / refArea : 0;
			this.lengthRatio = refLength > 0 ? configuration.getLengthAerodynamic() / refLength : 0;
		}
	}

	private SanitizerGeometry sanitizerGeometry = null;

	private SanitizerGeometry sanitizerGeometry(FlightConfiguration configuration) {
		SanitizerGeometry g = sanitizerGeometry;
		long stageMask = 0;
		int stages = configuration.getRocket().getStageCount();
		for (int i = 0; i < stages; i++) {
			if (configuration.isStageActive(i)) {
				stageMask |= 1L << (i & 63);
			}
		}
		if (g == null || g.configuration != configuration || g.configModID != configuration.getModID()
				|| g.rocketModID != configuration.getRocket().getModID() || g.stageMask != stageMask) {
			g = new SanitizerGeometry(configuration, stageMask);
			sanitizerGeometry = g;
		}
		return g;
	}

	/**
	 * Maximum physically reasonable raw pitching moment coefficient Cm.
	 * Cm = CN * xCP / refLen; for a slender rocket with fineness ratio L/D = 50
	 * and CN = MAX_REASONABLE_CN, Cm_max ~ 100 * 0.75 * 50 = 3750.
	 * Only values above this constant indicate a numerical blow-up (NaN propagation
	 * producing a huge finite Cm rather than the expected Infinity/NaN).
	 *
	 * IMPORTANT: The old limit of 50 was catastrophically wrong for slender rockets
	 * (e.g. Proteus 6, L/D ≈ 28.5), where the physical Cm about the nose is ~105.
	 * Clamping to 50 inverted the stability sign, causing the rocket to tumble.
	 * The correct check for aerodynamic stability is Cm_at_CG = Cm - CN*xCG/refLen,
	 * computed in the flight stepper — that quantity is naturally small (O(CN * SM))
	 * for any stable rocket, regardless of fineness ratio.
	 */
	private static final double MAX_REASONABLE_CM = MAX_REASONABLE_CN * 50.0; // 5000

	/**
	 * Sanitize aerodynamic force coefficients to prevent simulation divergence.
	 * Catches NaN, Infinity, and extreme values from transonic singularities
	 * or other numerical issues in the component calculators.
	 */
	// Per-instance counter so each simulation run gets independent clamp logging.
	// Previously static, which meant Byrum (first in benchmark) consumed all 3 log
	// slots and Proteus 6's destabilizing Cm clamps fired silently.
	private int sanitizeWarningCount = 0;

	/**
	 * Minimum Mach at which aerodynamic coefficients and angle of attack are
	 * physically meaningful enough to warn the user about.
	 * <p>
	 * Coefficients are normalised by dynamic pressure, so they diverge as V approaches
	 * zero purely by construction: skin friction alone gives Cf ~ Re^(-1/5) (turbulent)
	 * or Re^(-1/2) (laminar), which is unbounded at V = 0, while the force it produces
	 * (CD * q * A) still tends to zero. Angle of attack degenerates the same way -- once
	 * the velocity vector is near zero its direction is numerical noise, so AoA swings
	 * wildly on the pad, at apogee, and through the coast reversal.
	 * <p>
	 * Below this threshold the clamp is routine hygiene rather than evidence of a
	 * modelling failure, so it is applied silently. Stock example rockets were raising
	 * HIGH-priority "coefficient clamped" warnings at M ~ 0.006 (about 2 m/s) purely
	 * from this effect. 0.05 is roughly 17 m/s at sea level -- below any realistic
	 * launch-rail exit speed, so genuine low-speed warnings are still reported.
	 */
	private static final double AERO_WARNING_MIN_MACH = 0.05;

	private void sanitizeForces(AerodynamicForces forces, FlightConditions conditions,
			SanitizerGeometry geometry, WarningSet warnings) {
		boolean clamped = false;

		// Geometric ceilings (MAX_SECTION_FORCE_COEFFICIENT and its neighbours), never below
		// the fixed ones, which still apply to an ordinary rocket.
		double maxCn = Math.max(MAX_REASONABLE_CN, MAX_SECTION_FORCE_COEFFICIENT * geometry.sideAreaRatio);
		double maxCm = Math.max(MAX_REASONABLE_CM, maxCn * geometry.lengthRatio);

		// Drag ceiling grows with angle of attack; see MAX_CD_AOA_GAIN. Broadside the
		// drag is bounded by the same section force coefficient on the side area.
		double sinAoa = Math.sin(conditions.getAOA());
		double sin2 = sinAoa * sinAoa;
		double axialCd = MAX_FRONTAL_DRAG_COEFFICIENT * geometry.frontalAreaRatio
				+ MAX_FRICTION_COEFFICIENT * Math.PI * geometry.sideAreaRatio;
		double maxCd = Math.max(MAX_REASONABLE_CD * (1.0 + MAX_CD_AOA_GAIN * sin2),
				(1.0 - sin2) * axialCd + sin2 * maxCn);

		// Sanitize drag coefficients
		double cd = forces.getCD();
		if (!Double.isFinite(cd) || cd > maxCd) {
			forces.setCD(maxCd);
			forces.setCDaxial(maxCd);
			clamped = true;
		}

		double cdAxial = forces.getCDaxial();
		if (!Double.isFinite(cdAxial) || Math.abs(cdAxial) > maxCd) {
			forces.setCDaxial(Math.copySign(maxCd, cdAxial));
			clamped = true;
		}

		// Sanitize normal force coefficient
		double cn = forces.getCN();
		if (!Double.isFinite(cn) || Math.abs(cn) > maxCn) {
			forces.setCN(Math.copySign(maxCn, Double.isFinite(cn) ? cn : 0));
			clamped = true;
		}

		// Sanitize pitching moment.
		// Only zero out non-finite (NaN/Infinity) values; the raw Cm about the
		// nose is legitimately large for slender rockets (see MAX_REASONABLE_CM).
		double cm = forces.getCm();
		if (!Double.isFinite(cm)) {
			forces.setCm(0);
			clamped = true;
		} else if (Math.abs(cm) > maxCm) {
			forces.setCm(Math.copySign(maxCm, cm));
			clamped = true;
		}

		// Sanitize side force
		double cside = forces.getCside();
		if (!Double.isFinite(cside)) {
			forces.setCside(0);
			clamped = true;
		}

		// The clamp itself always applies -- it is what stops NaN/Infinity reaching the
		// stepper. Only surface it to the user where the coefficient is meaningful; see
		// AERO_WARNING_MIN_MACH.
		if (clamped && conditions.getMach() >= AERO_WARNING_MIN_MACH) {
			if (sanitizeWarningCount < 3) {
				logger.warn("Clamped aero coefficients at M={} (CD={}, CN={}, Cm={}); further warnings suppressed",
						conditions.getMach(), cd, cn, cm);
				sanitizeWarningCount++;
			}
			warnings.add(Warning.FORCE_COEFFICIENT_CLAMPED);
		}
	}

	/** AoA at which the asymmetric forebody vortices start to form (20 deg). */
	private static final double VORTEX_AOA_ONSET = Math.toRadians(20.0);
	/** AoA at which the vortex side force reaches its plateau (40 deg). */
	private static final double VORTEX_AOA_SATURATE = Math.toRadians(40.0);
	/** AoA above which the side force starts to fade out (60 deg). */
	private static final double VORTEX_AOA_FADE_START = Math.toRadians(60.0);
	/** AoA above which the wake sheds periodically and the steady side force is gone (80 deg). */
	private static final double VORTEX_AOA_FADE_END = Math.toRadians(80.0);
	/** Peak side force as a fraction of the forebody normal force. */
	private static final double VORTEX_KV = 0.20;
	/** Non-dimensional roll rate p d / (2V) below which spin does not disturb the vortices. */
	private static final double VORTEX_SPIN_ONSET = 0.005;
	/** Non-dimensional roll rate above which spin has removed the steady asymmetry. */
	private static final double VORTEX_SPIN_SUPPRESSED = 0.02;

	/**
	 * Apply the asymmetric forebody vortex side force at high angle of attack.
	 * <p>
	 * Above about 20 deg the vortex pair shed from a slender forebody becomes
	 * asymmetric, producing a side force of the order of the forebody normal force.
	 * The model follows the trends of Ericsson &amp; Reding ("Asymmetric Vortex
	 * Shedding from Bodies of Revolution", AIAA Progress in Astronautics and
	 * Aeronautics Vol. 104, 1986) and Champigny ("Lateral Aerodynamics of a Missile at
	 * High Angles of Attack", AGARD CP-536, 1994):
	 * <ul>
	 * <li>magnitude up to {@link #VORTEX_KV} times the forebody normal force, ramping in
	 *     from 20 to 40 deg and fading out from 60 to 80 deg, where the wake turns to
	 *     periodic shedding with no mean side force;</li>
	 * <li>direction fixed to the body: the asymmetry is triggered by nose
	 *     micro-asymmetries, so the side force varies with the roll orientation of the
	 *     body relative to the crossflow. It is modelled as proportional to
	 *     sin(theta), theta being the crossflow direction in body coordinates, which
	 *     is deterministic and averages to zero over a roll revolution, so a rolling
	 *     vehicle gets no systematic one-sided force;</li>
	 * <li>suppressed by spin, which smears the separation lines (p d / 2V of about
	 *     0.01-0.02);</li>
	 * <li>acting at the forebody load centre, with the matching yawing moment.</li>
	 * </ul>
	 */
	static void applyAsymmetricVortexShedding(FlightConditions conditions, AerodynamicForces total) {
		double alpha = conditions.getAOA();
		if (alpha <= VORTEX_AOA_ONSET || alpha >= VORTEX_AOA_FADE_END) {
			return;
		}
		double cnForebody = total.getForebodyCN();
		double xForebody = total.getForebodyX();
		if (!Double.isFinite(cnForebody) || !Double.isFinite(xForebody) || cnForebody == 0) {
			return;
		}

		double alphaFactor;
		if (alpha < VORTEX_AOA_SATURATE) {
			alphaFactor = smoothStep((alpha - VORTEX_AOA_ONSET) / (VORTEX_AOA_SATURATE - VORTEX_AOA_ONSET));
		} else if (alpha <= VORTEX_AOA_FADE_START) {
			alphaFactor = 1.0;
		} else {
			alphaFactor = 1.0 - smoothStep((alpha - VORTEX_AOA_FADE_START)
					/ (VORTEX_AOA_FADE_END - VORTEX_AOA_FADE_START));
		}

		double velocity = conditions.getVelocity();
		double spinFactor = 1.0;
		if (velocity > MathUtil.EPSILON) {
			double pHat = Math.abs(conditions.getRollRate()) * conditions.getRefLength() / (2.0 * velocity);
			spinFactor = 1.0 - smoothStep((pHat - VORTEX_SPIN_ONSET) / (VORTEX_SPIN_SUPPRESSED - VORTEX_SPIN_ONSET));
		}

		double cy = VORTEX_KV * cnForebody * alphaFactor * spinFactor * Math.sin(conditions.getTheta());
		if (cy == 0) {
			return;
		}

		// The side force is always applied; the accompanying HIGH_AOA_VORTEX advisory is
		// raised by BasicEventSimulationEngine, which can inhibit it while tumbling, under
		// a deployed recovery device, or on the ground.
		total.setCside(total.getCside() + cy);
		total.setCyaw(total.getCyaw() + cy * xForebody / conditions.getRefLength());
	}

	/** C1 smooth step from 0 at u &lt;= 0 to 1 at u &gt;= 1. */
	private static double smoothStep(double u) {
		if (u <= 0) {
			return 0;
		}
		if (u >= 1) {
			return 1;
		}
		return u * u * (3.0 - 2.0 * u);
	}
}
