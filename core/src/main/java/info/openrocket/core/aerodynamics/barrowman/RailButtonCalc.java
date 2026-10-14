package info.openrocket.core.aerodynamics.barrowman;

import java.util.List;
import java.util.concurrent.ConcurrentHashMap;

import info.openrocket.core.aerodynamics.shocks.ObliqueShockSolver;
import info.openrocket.core.aerodynamics.shocks.PrandtlMeyerExpansion;
import info.openrocket.core.util.CoordinateIF;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

import info.openrocket.core.aerodynamics.AblationConfig;
import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.RailButton;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.util.MathUtil;
import info.openrocket.core.util.Transformation;

public class RailButtonCalc extends RocketComponentCalc {
	private final static Logger log = LoggerFactory.getLogger(RailButtonCalc.class);

	private static final double GAMMA = 1.4;

	// Phase 7c: Blend from upstream's subsonic model to the supersonic protuberance model
	private static final double WAVE_DRAG_BLEND_LOW = 0.8;
	private static final double WAVE_DRAG_BLEND_HIGH = 1.1;

	// Phase 7c: Body interference friction penalty factor
	private static final double INTERFERENCE_FRICTION_PENALTY = 0.20;
	// Interference extends downstream over this many button heights
	private static final double INTERFERENCE_LENGTH_FACTOR = 3.0;

	// values transcribed from Gowen and Perkins, "Drag of Circular Cylinders for a
	// Wide Range
	// of Reynolds Numbers and Mach Numbers", NACA Technical Note 2960, Figure 7
	private static final List<Double> cdDomain = List.of(0.0, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 1.0, 1.6, 2.0, 2.8, 100.0);
	private static final List<Double> cdRange = List.of(1.2, 1.22, 1.25, 1.3, 1.4, 1.5, 1.6, 2.1, 1.5, 1.45, 1.33,
			1.33);

	private final RailButton button;

	public RailButtonCalc(RocketComponent component) {
		super(component);

		// need to stash the button
		button = (RailButton) component;
	}

	@Override
	public double calculateFrictionCD(FlightConditions conditions, double componentCf, WarningSet warnings) {
		// very small relative surface area, and slick
		return 0.0;
	}

	@Override
	public void calculateNonaxialForces(FlightConditions conditions, Transformation transform,
			AerodynamicForces forces, WarningSet warnings) {
		// Nothing to be done
	}

	@Override
	public double calculatePressureCD(FlightConditions conditions,
			double stagnationCD, double baseCD, WarningSet warnings) {

		// compute button reference area
		final double buttonHt = button.getTotalHeight();
		final double outerArea = buttonHt * button.getOuterDiameter();
		final double notchArea = (button.getOuterDiameter() - button.getInnerDiameter()) * button.getInnerHeight();
		final double refArea = outerArea - notchArea;

		double mach = conditions.getMach();

		if (AblationConfig.railButtonBoundaryLayerImmersion) {
			double immersed = calculateImmersedPressureCD(conditions, refArea);
			return Double.isFinite(immersed) ? immersed : 0;
		}

		// Upstream OpenRocket's model up to M 0.8, the supersonic shock/expansion
		// model (with its wake interference) from M 1.1, and a smoothstep between.
		double result;
		if (mach <= WAVE_DRAG_BLEND_LOW) {
			result = calculateSubsonicPressureCD(conditions, stagnationCD, refArea);
		} else if (mach >= WAVE_DRAG_BLEND_HIGH) {
			result = calculateSupersonicPressureCD(conditions, mach, refArea);
		} else {
			// The supersonic model only exists from M 1.1, so continue it below with
			// its tangent there (value and slope), which keeps the blend C1.
			final double h = 0.01;
			double atHigh = calculateSupersonicPressureCD(conditions, WAVE_DRAG_BLEND_HIGH, refArea);
			double slope = (calculateSupersonicPressureCD(conditions, WAVE_DRAG_BLEND_HIGH + h, refArea) - atHigh) / h;
			double supersonicCd = atHigh + slope * (mach - WAVE_DRAG_BLEND_HIGH);
			double subsonicCd = calculateSubsonicPressureCD(conditions, stagnationCD, refArea);
			double t = (mach - WAVE_DRAG_BLEND_LOW) / (WAVE_DRAG_BLEND_HIGH - WAVE_DRAG_BLEND_LOW);
			double w = t * t * (3 - 2 * t); // C1-continuous smoothstep
			result = (1 - w) * subsonicCd + w * supersonicCd;
		}

		// Defensive: rail-button drag is tiny (~0.5-2% of total Cd), and
		// BarrowmanCalculator silently zeros non-finite component Cd without
		// a WarningSet entry. If a shock solver or PM expansion produces a
		// NaN/Inf at an edge case, return 0 rather than letting the silent
		// zeroing mask a real drag contribution elsewhere.
		if (!Double.isFinite(result)) {
			log.debug("RailButtonCalc produced non-finite pressureCD at M={}; clamping to 0", mach);
			return 0;
		}
		return result;
	}

	// ==================== Boundary-layer immersion (AblationConfig.railButtonBoundaryLayerImmersion) ====================

	/** Mach step and range of the uniform-inflow face coefficient table. */
	private static final double UNIFORM_TABLE_DM = 0.01;
	private static final double UNIFORM_TABLE_MAX_MACH = 12.0;
	/** Strips across the immersed part of the button. */
	private static final int IMMERSION_STRIPS = 24;

	/** Face drag coefficient (on the button frontal area) in uniform inflow, versus Mach; built on first use. */
	private double[] uniformFaceCd = null;

	/**
	 * Drag coefficient of the button face, on its frontal area, in a uniform stream at Mach
	 * {@code m}: below M 0.8 the Gowen &amp; Perkins (NACA TN 2960) cylinder Cd times the stagnation
	 * factor of upstream OpenRocket's model; from M 1.1 the shock-expansion front/rear pressure
	 * difference of {@link #calculateSupersonicPressureCD}; a smoothstep in between.
	 */
	private static double uniformFaceCdDirect(double totalHeight, double outerDiameter, double m) {
		double sub = MathUtil.interpolate(cdDomain, cdRange, m)
				* info.openrocket.core.aerodynamics.BarrowmanDragCalculator.calculateStagnationCD(m);
		if (m <= WAVE_DRAG_BLEND_LOW) {
			return sub;
		}
		double sup = supersonicFaceCd(totalHeight, outerDiameter, Math.max(m, WAVE_DRAG_BLEND_HIGH));
		if (m >= WAVE_DRAG_BLEND_HIGH) {
			return sup;
		}
		double t = (m - WAVE_DRAG_BLEND_LOW) / (WAVE_DRAG_BLEND_HIGH - WAVE_DRAG_BLEND_LOW);
		double w = t * t * (3 - 2 * t);
		return (1 - w) * sub + w * sup;
	}

	/** Front-minus-rear pressure coefficient of {@link #calculateSupersonicPressureCD}, without area scaling. */
	private static double supersonicFaceCd(double totalHeight, double outerDiameter, double mach) {
		final double thetaP = Math.atan2(totalHeight, outerDiameter / 2.0);
		double cpFront;
		double maxDeflection;
		try {
			maxDeflection = ObliqueShockSolver.maxDeflectionAngle(mach, GAMMA);
		} catch (Exception e) {
			maxDeflection = 0;
		}
		if (maxDeflection > thetaP && thetaP > 0) {
			try {
				ObliqueShockSolver.ObliqueShockResult r = ObliqueShockSolver.solve(mach, thetaP, GAMMA, true);
				cpFront = 2.0 / (GAMMA * mach * mach) * (r.pressureRatio - 1.0);
			} catch (IllegalArgumentException e) {
				cpFront = calculateNormalShockCp(mach);
			}
		} else {
			cpFront = calculateNormalShockCp(mach);
		}
		double cpRear;
		if (PrandtlMeyerExpansion.expansionFails(mach, thetaP, GAMMA)) {
			// the value of the catch below, without the exception
			cpRear = -2.0 / (GAMMA * mach * mach);
		} else {
			try {
				double m2 = PrandtlMeyerExpansion.downstreamMach(mach, thetaP, GAMMA);
				cpRear = 2.0 / (GAMMA * mach * mach) * (PrandtlMeyerExpansion.pressureRatio(mach, m2, GAMMA) - 1.0);
			} catch (IllegalArgumentException e) {
				cpRear = -2.0 / (GAMMA * mach * mach);
			}
		}
		return Math.max(0, cpFront - cpRear);
	}

	/** Key of {@link #FACE_TABLES}: the exact bits of the only geometry the table depends on. */
	private record FaceTableKey(double totalHeight, double outerDiameter) {
	}

	/** Bound on {@link #FACE_TABLES}; it is cleared when full. */
	private static final int FACE_TABLE_CACHE_SIZE = 64;

	/**
	 * Uniform-inflow face tables per button geometry. A table is a pure function of the
	 * button's total height and outer diameter, but every new calculator (each simulation,
	 * each aerodynamic probe) built it again: 1201 oblique-shock and Prandtl-Meyer solves.
	 * A table is shared read-only once published; a lookup returns the table that building
	 * it again would produce, bit for bit, whatever the order of evaluation.
	 */
	private static final ConcurrentHashMap<FaceTableKey, double[]> FACE_TABLES = new ConcurrentHashMap<>();

	private static double[] buildUniformFaceCd(double totalHeight, double outerDiameter) {
		int n = (int) Math.round(UNIFORM_TABLE_MAX_MACH / UNIFORM_TABLE_DM) + 1;
		double[] table = new double[n];
		for (int i = 0; i < n; i++) {
			table[i] = uniformFaceCdDirect(totalHeight, outerDiameter, i * UNIFORM_TABLE_DM);
		}
		return table;
	}

	private double uniformFaceCd(double m) {
		double[] table = uniformFaceCd;
		if (table == null) {
			FaceTableKey key = new FaceTableKey(button.getTotalHeight(), button.getOuterDiameter());
			table = FACE_TABLES.get(key);
			if (table == null) {
				table = buildUniformFaceCd(key.totalHeight(), key.outerDiameter());
				if (FACE_TABLES.size() >= FACE_TABLE_CACHE_SIZE) {
					FACE_TABLES.clear();
				}
				FACE_TABLES.put(key, table);
			}
			uniformFaceCd = table;
		}
		double pos = MathUtil.clamp(m, 0, UNIFORM_TABLE_MAX_MACH) / UNIFORM_TABLE_DM;
		int i = Math.min((int) pos, table.length - 2);
		double f = pos - i;
		return table[i] + f * (table[i + 1] - table[i]);
	}

	/**
	 * Rail-button drag with the face immersed in the body boundary layer, at every Mach number.
	 * <p>
	 * A protuberance lower than the boundary layer feels the dynamic pressure of the boundary-layer
	 * flow over its height, not that of the outer flow (Hoerner, "Fluid-Dynamic Drag", 1965,
	 * p. 5-6, Eq. 9, q_eff/q ~ 0.75 (h/delta)^(1/3); supersonic steps p. 20-14). Each strip of the
	 * face at height y is charged the uniform-inflow face coefficient at the local Mach number of a
	 * 1/7-power turbulent profile with Crocco-Busemann temperature, times the local-to-edge dynamic
	 * pressure ratio; the part above the boundary layer keeps the free-stream value. This is the
	 * planar form of {@link info.openrocket.core.aerodynamics.BarrowmanDragCalculator#boundaryLayerImmersedCd},
	 * with the boundary-layer thickness of the same Van Driest II momentum-thickness estimate.
	 * Upstream OpenRocket's subsonic model used the mean speed of a LINEAR profile, which puts the
	 * lower half of the button in nearly still air (q_eff/q ~ 0.01 for a low-profile button where
	 * the 1/7-power profile gives ~0.5); its supersonic successor ignored the boundary layer.
	 */
	private double calculateImmersedPressureCD(FlightConditions conditions, double refArea) {
		final double mach = conditions.getMach();
		final double sRef = conditions.getRefArea();
		if (mach < MathUtil.EPSILON || sRef < 1e-12) {
			return 0;
		}
		final double h = button.getTotalHeight();
		final double tEdge = conditions.getAtmosphericConditions().getTemperature();
		final double k = AblationConfig.vd2RecoveryOverride * (GAMMA - 1.0) / 2.0 * mach * mach;
		final double cdEdge = uniformFaceCd(mach);
		final CoordinateIF[] instanceOffsets = button.getInstanceOffsets();

		double sum = 0;
		int n = button.getInstanceCount();
		for (int inst = 0; inst < n; inst++) {
			double x = (button.toAbsolute(instanceOffsets[inst]))[0].getX();
			double delta = info.openrocket.core.aerodynamics.BarrowmanDragCalculator
					.turbulentBoundaryLayerThickness(x, mach, tEdge, conditions);
			double cd;
			if (!(delta > 0) || h <= 0) {
				cd = cdEdge;
			} else {
				double uTop = Math.min(1.0, Math.pow(h / delta, 1.0 / 7.0));
				double du = uTop / IMMERSION_STRIPS;
				double acc = 0;
				for (int i = 0; i < IMMERSION_STRIPS; i++) {
					double u = (i + 0.5) * du;
					double temperatureRatio = 1.0 + k * (1.0 - u * u);
					double qRatio = u * u / temperatureRatio;
					double localMach = mach * u / Math.sqrt(temperatureRatio);
					double dy = 7.0 * delta * Math.pow(u, 6) * du;
					acc += qRatio * uniformFaceCd(localMach) * dy;
				}
				acc += cdEdge * Math.max(0.0, h - Math.min(h, delta));
				cd = acc / h;
			}
			sum += cd;
		}
		double faceCd = sum / n;

		// Wake interference friction of the supersonic model, blended in as before.
		double t = MathUtil.clamp((mach - WAVE_DRAG_BLEND_LOW) / (WAVE_DRAG_BLEND_HIGH - WAVE_DRAG_BLEND_LOW), 0, 1);
		double w = t * t * (3 - 2 * t);
		return faceCd * refArea / sRef + w * calculateInterferenceDrag(conditions);
	}

	/**
	 * Upstream OpenRocket's rail button drag: the Gowen &amp; Perkins cylinder Cd at
	 * the mean Mach number over the button height inside the boundary layer,
	 * scaled by the stagnation pressure coefficient.
	 */
	private double calculateSubsonicPressureCD(FlightConditions conditions,
			double stagnationCD, double refArea) {

		final CoordinateIF[] instanceOffsets = button.getInstanceOffsets();
		final double buttonHt = button.getTotalHeight();

		// accumulate Cd contribution from each rail button. If velocity is 0 just set
		// CDmul to a value previously computed for velocity MathUtil.EPSILON and skip
		// the loop to avoid division by 0
		double CDmul = 0.0;
		if (conditions.getMach() > MathUtil.EPSILON) {
			for (int i = 0; i < button.getInstanceCount(); i++) {

				// boundary layer thickness at the button location
				double x = (button.toAbsolute(instanceOffsets[i]))[0].getX();
				double rex = calculateReynoldsNumber(x, conditions);
				double del = 0.37 * x / Math.pow(rex, 0.2);

				// mean airspeed over the button, assuming a linear boundary layer profile
				double mach;
				if (buttonHt > del) {
					mach = (buttonHt - 0.5 * del) * conditions.getMach() / buttonHt;
				} else {
					mach = MathUtil.map(buttonHt / 2.0, 0, del, 0, conditions.getMach());
				}

				// Cd as a function of Mach, converted to an "effective Cd" based on the
				// rocket velocity, since later drag calculations ignore the boundary layer
				double cd = MathUtil.interpolate(cdDomain, cdRange, mach);
				cd = cd * MathUtil.pow2(mach) / MathUtil.pow2(conditions.getMach());
				CDmul += cd;
			}

			// BarrowmanCalculator multiplies by the instance count, so return the mean
			CDmul /= button.getInstanceCount();
		} else {
			// value at velocity of MathUtil.EPSILON
			CDmul = 8.786395072609939E-4;
		}

		return CDmul * stagnationCD * refArea / conditions.getRefArea();
	}

	/**
	 * Phase 7c: Supersonic protuberance wave drag.
	 * <p>
	 * At M > 1, rail buttons and launch lugs generate wave drag via oblique
	 * or detached bow shocks. The drag depends on whether the button's effective
	 * deflection angle allows an attached oblique shock.
	 * <p>
	 * <b>Attached shock</b> (sharp protuberance, deflection < max):
	 * Front face Cp from oblique shock pressure coefficient.
	 * <p>
	 * <b>Detached shock</b> (blunt protuberance, deflection > max):
	 * Front face Cp from the normal-shock pitot (stagnation) pressure coefficient.
	 * <p>
	 * Rear face pressure is reduced by Prandtl-Meyer expansion around the
	 * trailing shoulder.
	 * <p>
	 * Body interference: 20% friction penalty over 3h downstream of the
	 * protuberance.
	 *
	 * @param conditions flight conditions
	 * @param mach       Mach number to evaluate at (&gt;= 1)
	 * @param refArea    button frontal area with the notch removed
	 * @return pressure drag coefficient referenced to vehicle S_ref
	 */
	private double calculateSupersonicPressureCD(FlightConditions conditions, double mach, double refArea) {
		double sRef = conditions.getRefArea();
		if (sRef < 1e-12 || mach < 1.0) {
			return 0;
		}

		final double buttonHt = button.getTotalHeight();
		final double outerDiam = button.getOuterDiameter();

		// Effective deflection angle of the protuberance
		// For a rail button, approximate as atan(height / half-diameter)
		double thetaP = Math.atan2(buttonHt, outerDiam / 2.0);

		// Determine if shock is attached or detached
		double maxDeflection;
		try {
			maxDeflection = ObliqueShockSolver.maxDeflectionAngle(mach, GAMMA);
		} catch (Exception e) {
			maxDeflection = 0;
		}

		double cpFront;
		boolean attached = maxDeflection > thetaP && thetaP > 0;

		if (attached) {
			// Attached oblique shock
			try {
				ObliqueShockSolver.ObliqueShockResult result =
						ObliqueShockSolver.solve(mach, thetaP, GAMMA, true);
				cpFront = 2.0 / (GAMMA * mach * mach) * (result.pressureRatio - 1.0);
			} catch (IllegalArgumentException e) {
				// Fallback to normal shock
				cpFront = calculateNormalShockCp(mach);
			}
		} else {
			// Detached shock — use normal shock stagnation Cp
			cpFront = calculateNormalShockCp(mach);
		}

		// Rear face: Prandtl-Meyer expansion around trailing shoulder
		double cpRear = 0;
		if (mach > 1.0 && PrandtlMeyerExpansion.expansionFails(mach, thetaP, GAMMA)) {
			// the value of the catch below, without the exception
			cpRear = -2.0 / (GAMMA * mach * mach);
		} else if (mach > 1.0) {
			try {
				// The trailing shoulder turns the flow by approximately thetaP
				double m2 = PrandtlMeyerExpansion.downstreamMach(mach, thetaP, GAMMA);
				double pRatio = PrandtlMeyerExpansion.pressureRatio(mach, m2, GAMMA);
				cpRear = 2.0 / (GAMMA * mach * mach) * (pRatio - 1.0); // negative (expansion)
			} catch (IllegalArgumentException e) {
				// Expansion exceeds limits — assume vacuum on rear (Cp = -2/(gamma*M^2))
				cpRear = -2.0 / (GAMMA * mach * mach);
			}
		}

		// Net wave drag = (Cp_front - Cp_rear) * A_frontal / S_ref, on the same frontal area
		// as the subsonic model (notch removed) so the M 0.8-1.1 blend joins consistent areas
		double cdWave = (cpFront - cpRear) * refArea / sRef;

		// Body interference: 20% friction penalty over 3h downstream
		double cdInterference = calculateInterferenceDrag(conditions);

		return Math.max(0, cdWave) + cdInterference;
	}

	/**
	 * Pressure coefficient on a face behind a detached (normal) shock: the pitot
	 * stagnation pressure (Rayleigh pitot formula), not the static pressure
	 * immediately behind the shock.
	 */
	private static double calculateNormalShockCp(double mach) {
		if (mach <= 1.0) return 0;
		return SymmetricComponentCalc.calculateCpMax(mach, GAMMA);
	}

	/**
	 * Phase 7c: Body interference friction drag from protuberance wake.
	 * <p>
	 * The disturbed wake behind a protuberance increases skin friction on the
	 * body surface downstream. The penalty is approximately 20% of the local
	 * friction coefficient over a length of 3h (3 button heights).
	 *
	 * @param conditions flight conditions
	 * @return interference drag coefficient referenced to vehicle S_ref
	 */
	private double calculateInterferenceDrag(FlightConditions conditions) {
		if (conditions.getMach() < MathUtil.EPSILON) return 0;

		double sRef = conditions.getRefArea();
		if (sRef < 1e-12) return 0;

		final double buttonHt = button.getTotalHeight();
		final double outerDiam = button.getOuterDiameter();

		// Interference area: strip on body downstream, width ~ outerDiam, length ~ 3*buttonHt
		double interferenceLength = INTERFERENCE_LENGTH_FACTOR * buttonHt;
		double interferenceArea = interferenceLength * outerDiam;

		// Local skin friction coefficient (approximate)
		double cf = 0.003; // reasonable turbulent Cf estimate
		if (componentAbsoluteX > 0.01 && conditions.getVelocity() > 1) {
			double nu = conditions.getAtmosphericConditions().getKinematicViscosity();
			if (nu > 0) {
				double reX = conditions.getVelocity() * componentAbsoluteX / nu;
				if (reX > 1e4) {
					cf = 1.0 / MathUtil.pow2(1.50 * Math.log(reX) - 5.6);
				}
			}
		}

		return INTERFERENCE_FRICTION_PENALTY * cf * interferenceArea / sRef;
	}
}
