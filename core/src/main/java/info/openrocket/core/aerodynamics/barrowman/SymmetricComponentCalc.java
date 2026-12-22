package info.openrocket.core.aerodynamics.barrowman;

import static info.openrocket.core.models.atmosphere.AtmosphericConditions.GAMMA;
import static info.openrocket.core.util.MathUtil.pow2;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Objects;
import java.util.concurrent.ConcurrentHashMap;

import info.openrocket.core.aerodynamics.AblationConfig;
import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.ShockGeometry;
import info.openrocket.core.models.atmosphere.AtmosphericConditions;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.BarrowmanDragCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.aerodynamics.shocks.NormalShockRelations;
import info.openrocket.core.aerodynamics.shocks.ObliqueShockSolver;
import info.openrocket.core.aerodynamics.shocks.PrandtlMeyerExpansion;
import info.openrocket.core.logging.Warning;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.SymmetricComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.util.BugException;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.CoordinateIF;
import info.openrocket.core.util.LinearInterpolator;
import info.openrocket.core.util.MathUtil;
import info.openrocket.core.util.PolyInterpolator;
import info.openrocket.core.util.Transformation;

import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

/**
 * Calculates the aerodynamic properties of a <code>SymmetricComponent</code>.
 * <p>
 * CP and CNa are calculated by the Barrowman method extended to account for
 * body lift by the method presented by Galejs. Through the transonic range the
 * viscous crossflow term blends into Jorgensen's (NASA TR R-474) form, so each
 * of the two normal-force terms keeps its own centre of pressure at all Mach.
 *
 *
 * @author Sampo Niskanen <sampo.niskanen@iki.fi>
 */
public class SymmetricComponentCalc extends RocketComponentCalc {

	private final static Logger log = LoggerFactory.getLogger(SymmetricComponentCalc.class);

	public static final double BODY_LIFT_K = 1.1;

	/**
	 * Crossflow drag coefficient Cd_c as a function of crossflow Mach number,
	 * based on Jorgensen (NASA TR R-474, 1977). At low crossflow Mach, Cd_c = 1.2
	 * (circular cylinder, Hoerner "Fluid-Dynamic Drag" Ch. 3). It rises through the
	 * transonic range to 1.8 at M_c 1.2 and then falls with the supersonic cylinder
	 * data of Gowen &amp; Perkins (NACA TN 2960, 1953): 1.5 at M_c 1.6, 1.45 at 2.0 and
	 * 1.33 from 2.8, the same values RailButtonCalc uses for its cylinder. Penland
	 * (NACA RM L54A14) found the cylinder Cd essentially constant above M 4, and the
	 * modified-Newtonian limit, (2/3) Cp_max + base = 1.23 + ~0.1, agrees.
	 * <p>
	 * The supersonic branch used to keep rising to 2.0 from M_c 3 on. That is the
	 * absolute bound Cp_max + |Cp_vacuum| (the whole face at stagnation pressure and a
	 * vacuum behind), 50 % above the cylinder data, and it over-predicted the
	 * normal force of any body broadside to a supersonic stream by the same amount.
	 */
	private static final double SUBSONIC_CDC = 1.20;
	private static final double HYPERSONIC_CDC = 1.33;
	private static final LinearInterpolator crossflowCdcInterpolator = new LinearInterpolator(
			new double[] { 0.0, 0.2, 0.4, 0.6, 0.8, 0.9, 1.0, 1.2, 1.6, 2.0, 2.8, 5.0 },
			new double[] { 1.20, 1.20, 1.20, 1.25, 1.35, 1.50, 1.65, 1.80, 1.50, 1.45, HYPERSONIC_CDC,
					HYPERSONIC_CDC });

	/**
	 * Crossflow-drag proportionality factor eta (finite-cylinder / infinite-cylinder
	 * crossflow drag) versus body fineness, Jorgensen NASA TR R-474 (1977) after
	 * Allen &amp; Perkins NACA Report 1048 (1951).
	 */
	private static final LinearInterpolator jorgensenEtaInterpolator = new LinearInterpolator(
			new double[] { 1, 2, 4, 6, 8, 10, 14, 20, 28, 40, 60, 100 },
			new double[] { 0.54, 0.57, 0.60, 0.63, 0.65, 0.68, 0.70, 0.74, 0.78, 0.82, 0.86, 0.90 });

	/** Mach band over which the Galejs body-lift constant blends into Jorgensen's eta*Cd_c. */
	private static final double CROSSFLOW_BLEND_LOW = 0.8;
	private static final double CROSSFLOW_BLEND_HIGH = 1.2;

	/** Ogive shape parameter above which the tangent-ogive reference curve is blended in. */
	private static final double OGIVE_TANGENT_BLEND_START = 0.75;
	private static final double SUPERSONIC_BLEND_LOW = 1.3;
	private static final double SUPERSONIC_BLEND_HIGH = 1.5;
	private static final double MAX_SUPERSONIC_MACH = 10.0;
	private static final int SHOCK_EXPANSION_STRIPS = 100;
	/** Fraction of the cone detachment angle where blunt-profile Cp starts to turn Newtonian. */
	private static final double BLUNT_BLEND_START = 0.75;

	/** Fineness length / (d_fore - d_aft) of a 15 deg boattail, the steepest with attached supersonic flow. */
	private static final double ATTACHED_BOATTAIL_FINENESS = 0.5 / Math.tan(Math.toRadians(BoattailBasePressure.MAX_ANGLE_DEG));
	/** Hand-over from the subsonic nose curve to the Euler table (Mach). */
	private static final double EULER_BLEND_LOW = 0.8;
	private static final double EULER_BLEND_HIGH = 0.95;
	// Phase 4a: Modified Newtonian theory blending bounds
	private static final double NEWTONIAN_BLEND_LOW = 4.0;
	private static final double NEWTONIAN_BLEND_HIGH = 6.0;

	// Phase 4e: Model validity limits
	/** Maximum Mach with full model confidence. */
	static final double MACH_FULL_CONFIDENCE = 5.0;
	/** Maximum Mach with reduced confidence (Newtonian approximation). */
	static final double MACH_REDUCED_CONFIDENCE = 10.0;

	// Phase 3a: Transonic blending bounds for the boattail CNa fade
	private static final double STABILITY_BLEND_LOW = 0.8;
	private static final double STABILITY_BLEND_HIGH = 1.3;

	/** Bound on the number of cached pressure-drag curves (cleared when exceeded). */
	private static final int CURVE_CACHE_LIMIT = 256;
	private static final ConcurrentHashMap<CurveKey, PressureDragCurve> CURVE_CACHE = new ConcurrentHashMap<>();

	private final double length;
	private final double foreRadius, aftRadius;
	/** Spherical tip radius of a nose cone (m), NaN when not stated or not a nose. */
	private final double bluntTipRadius;
	private final double fineness;
	private final Transition.Shape shape;
	private final double param;
	private final double frontalArea;
	private final double fullVolume;
	private final double planformArea, planformCenter;
	private final double wetArea;
	private final double sinphi;
	private final double tipHalfAngle;
	/** Clipped transition profile (Transition.isClipped); part of the curve-cache key. */
	private final boolean clipped;
	/**
	 * Radius of the real (possibly clipped) profile at the strip stations
	 * x_i = length (i / SHOCK_EXPANSION_STRIPS)^2, for an expanding transition; null otherwise.
	 */
	private final double[] profileRadius;
	private final double jorgensenEta;
	private final SymmetricComponent symmetricComponent;
	/** Wave drag of this afterbody, built on first use ({@link #afterbodyWaveCD}). */
	private volatile AfterbodyWaveDrag afterbodyWave;

	/** Mach band over which the supersonic nose-cylinder lift is faded in (C1 at M 1). */
	private static final double NOSE_CYLINDER_BLEND_LOW = 1.0;
	private static final double NOSE_CYLINDER_BLEND_HIGH = 1.2;
	/** Nose fineness l_N / d for the DATCOM nose-cylinder charts; NaN when this is not a nose. */
	private final double noseFineness;
	/**
	 * Cylinders behind the nose (absolute fore-end X and length), in order, over all stages.
	 * The afterbody length is taken from them per evaluation, cut at the active body's aft
	 * end: getNextSymmetricComponent crosses stage boundaries, and this calc is kept across
	 * stage separation.
	 */
	private final double[] afterbodyStartX;
	private final double[] afterbodyLengths;
	/** Cone-cylinder chart (true) or ogive-cylinder chart (false). */
	private final boolean coneNose;

	/** {Integral of S(x) dx, integral of S(x) x dx} over the component, local x. */
	private final double[] volumeMoments;

	/** Simpson panels of {@link #volumeMoments(SymmetricComponent, double)}. */
	private static final int VOLUME_PANELS = 200;

	/**
	 * Volume of the component and its first moment, {integral of S(x) dx, integral of S(x) x dx}
	 * with S = pi r(x)^2 and x local, by Simpson's rule on the component's own profile.
	 */
	static double[] volumeMoments(SymmetricComponent component, double length) {
		if (!(length > 0)) {
			return new double[] { 0, 0 };
		}
		if (component instanceof BodyTube) {
			double s = Math.PI * pow2(component.getForeRadius());
			return new double[] { s * length, s * length * length / 2 };
		}
		double h = length / VOLUME_PANELS;
		double v = 0;
		double vx = 0;
		for (int i = 0; i <= VOLUME_PANELS; i++) {
			double x = i * h;
			double w = (i == 0 || i == VOLUME_PANELS) ? 1 : (i % 2 == 1 ? 4 : 2);
			double s = Math.PI * pow2(component.getRadius(x));
			v += w * s;
			vx += w * s * x;
		}
		return new double[] { v * h / 3, vx * h / 3 };
	}

	/**
	 * The component's volume and its first moment about the local origin, {integral of S dx,
	 * integral of S x dx}: the apparent-mass integrals of slender-body pitch damping.
	 */
	public double[] getVolumeMoments() {
		return volumeMoments;
	}

	public SymmetricComponentCalc(RocketComponent c) {
		super(c);
		if (!(c instanceof SymmetricComponent)) {
			throw new IllegalArgumentException("Illegal component type " + c);
		}
		SymmetricComponent component = (SymmetricComponent) c;
		symmetricComponent = component;

		length = component.getLength();
		if (length > 0) {
			foreRadius = component.getForeRadius();
			aftRadius = component.getAftRadius();
		} else { // If length is zero, the component is a disk, i.e. a zero-length tube, so match
					// the fore and aft diameter
			final double componentMaxR = Math.max(component.getForeRadius(), component.getAftRadius());
			foreRadius = aftRadius = componentMaxR;
		}
		bluntTipRadius = (c instanceof NoseCone) ? ((NoseCone) c).getBluntTipRadius() : Double.NaN;

		if (Math.abs(aftRadius - foreRadius) < 1e-9) {
			// Cylindrical body tube or degenerate geometry — use standard L/D definition
			double maxR = Math.max(aftRadius, foreRadius);
			fineness = (maxR > 1e-9) ? length / (2 * maxR) : 5.0;
		} else {
			fineness = length / (2 * Math.abs(aftRadius - foreRadius));
		}
		fullVolume = component.getFullVolume();
		volumeMoments = volumeMoments(component, length);
		planformArea = component.getComponentPlanformArea();
		planformCenter = component.getComponentPlanformCenter();

		wetArea = component.getComponentWetArea();

		if (component instanceof BodyTube) {
			shape = null;
			param = 0;
			frontalArea = 0;
			sinphi = 0;
			clipped = false;
		} else if (component instanceof Transition) {
			shape = ((Transition) component).getShapeType();
			param = ((Transition) component).getShapeParameter();
			clipped = ((Transition) component).isClipped();
			frontalArea = Math.abs(Math.PI * (foreRadius * foreRadius - aftRadius * aftRadius));

			double r = component.getRadius(0.99 * length);
			// Geometric slope at the base of the nose. Upstream OpenRocket forces
			// sinphi = 0 for tangent ogives, which zeroes their supersonic wave drag
			// altogether. Tangent ogives here take the LV-Haack reference curve
			// (buildOgiveCurve), whose subsonic part is zero as upstream's is, so the
			// geometric slope only changes the supersonic result.
			sinphi = (aftRadius - r) / MathUtil.hypot(aftRadius - r, 0.01 * length);
		} else {
			throw new UnsupportedOperationException("Unknown component type " +
					component.getComponentName());
		}

		// The tip angle, strip march and Newtonian integral use the real profile, including the
		// clip of clipped ELLIPSOID/POWER/HAACK shapes (exactClipLength).
		if (shape != null && foreRadius < aftRadius && length > 0.001) {
			double clip = clipped && foreRadius > 0 ? exactClipLength(shape, param, foreRadius, aftRadius, length)
					: Double.NaN;
			double dx = length * 1e-4;
			tipHalfAngle = Math.atan2(profileRadiusAt(component, clip, dx) - foreRadius, dx);
			profileRadius = new double[SHOCK_EXPANSION_STRIPS + 1];
			profileRadius[0] = foreRadius;
			for (int i = 1; i <= SHOCK_EXPANSION_STRIPS; i++) {
				double t = (double) i / SHOCK_EXPANSION_STRIPS;
				profileRadius[i] = profileRadiusAt(component, clip, length * t * t);
			}
		} else {
			tipHalfAngle = 0;
			profileRadius = null;
		}

		jorgensenEta = jorgensenEtaInterpolator.getValue(computeBodyFineness(component));

		// A pointed nose followed by a cylinder: DATCOM supersonic nose-cylinder lift
		if (shape != null && foreRadius < 1e-9 && aftRadius > 1e-9 && length > 0) {
			double d = 2 * aftRadius;
			List<double[]> cylinders = new ArrayList<>();
			SymmetricComponent s = component.getNextSymmetricComponent();
			for (int i = 0; s != null && i < 256; i++) {
				boolean cylinder = s.getLength() > 0
						&& Math.abs(s.getForeRadius() - aftRadius) <= 0.01 * aftRadius
						&& Math.abs(s.getAftRadius() - aftRadius) <= 0.01 * aftRadius;
				if (!cylinder) {
					break;
				}
				cylinders.add(new double[] { absoluteX(s), s.getLength() });
				s = s.getNextSymmetricComponent();
			}
			afterbodyStartX = new double[cylinders.size()];
			afterbodyLengths = new double[cylinders.size()];
			for (int i = 0; i < cylinders.size(); i++) {
				afterbodyStartX[i] = cylinders.get(i)[0];
				afterbodyLengths[i] = cylinders.get(i)[1];
			}
			noseFineness = length / d;
			coneNose = isConicalNose(shape, param, length, aftRadius);
		} else {
			noseFineness = Double.NaN;
			afterbodyStartX = new double[0];
			afterbodyLengths = new double[0];
			coneNose = false;
		}
	}

	/**
	 * Profile fullness, nose volume over that of the enclosing cylinder, at and below which a
	 * nose takes the cone-cylinder chart: that of the x^(3/4) power nose, 1 / (1 + 2 n) = 0.4.
	 * A cone has 1/3, a tangent ogive about 0.53.
	 */
	private static final double CONE_CHART_FULLNESS = 0.4;

	/**
	 * Whether a pointed nose takes the DATCOM cone-cylinder chart rather than the
	 * ogive-cylinder one. Besides cones and power noses with n &gt;= 3/4 this includes the
	 * near-conical ogives (a secant ogive tends to a cone as the parameter goes to 0) and
	 * parabolic noses (parameter 0 is a cone), by the same profile fullness as the power
	 * rule. Ellipsoid noses are blunt, outside both charts; they take the ogive chart as the
	 * nearer one.
	 */
	static boolean isConicalNose(Transition.Shape shape, double param, double length, double radius) {
		if (shape == Transition.Shape.CONICAL) {
			return true;
		}
		if (shape == Transition.Shape.POWER) {
			return param >= 0.75;
		}
		if (shape != Transition.Shape.OGIVE && shape != Transition.Shape.PARABOLIC) {
			return false;
		}
		// Simpson's rule on (r/R)^2 over the nose length
		int n = 400;
		double sum = 0;
		for (int i = 0; i <= n; i++) {
			// (double) i / n is exactly 1 at i == n, so x never rounds past length
			double r = shape.getRadius(length * ((double) i / n), radius, length, param) / radius;
			double w = (i == 0 || i == n) ? 1 : (i % 2 == 1 ? 4 : 2);
			sum += w * r * r;
		}
		return sum / (3.0 * n) <= CONE_CHART_FULLNESS;
	}

	/**
	 * Length of cylinder behind the nose, cut at the aft end of the active body when the
	 * shock-geometry pass provides it (a separated lower stage is not counted).
	 */
	private double noseAfterbodyLength() {
		double bodyAft = shockGeometry != null ? shockGeometry.getBodyAftX() : Double.NaN;
		double sum = 0;
		for (int i = 0; i < afterbodyLengths.length; i++) {
			double len = afterbodyLengths[i];
			if (!Double.isNaN(bodyAft)) {
				len = Math.min(len, bodyAft - afterbodyStartX[i]);
				if (len <= 1e-9) {
					break;
				}
			}
			sum += len;
		}
		return sum;
	}

	private static double absoluteX(RocketComponent c) {
		try {
			CoordinateIF[] abs = c.toAbsolute(Coordinate.NUL);
			return abs.length > 0 ? abs[0].getX() : 0;
		} catch (Exception e) {
			return 0;
		}
	}

	/**
	 * Fineness (length / maximum diameter) of the axial chain of symmetric
	 * components this component belongs to: Jorgensen's eta is a property of the
	 * whole body, not of one tube section.
	 */
	private static double computeBodyFineness(SymmetricComponent component) {
		final int maxChain = 256;
		double totalLength = component.getLength();
		double maxRadius = Math.max(component.getForeRadius(), component.getAftRadius());
		SymmetricComponent s = component.getPreviousSymmetricComponent();
		for (int i = 0; s != null && i < maxChain; i++) {
			totalLength += s.getLength();
			maxRadius = Math.max(maxRadius, Math.max(s.getForeRadius(), s.getAftRadius()));
			s = s.getPreviousSymmetricComponent();
		}
		s = component.getNextSymmetricComponent();
		for (int i = 0; s != null && i < maxChain; i++) {
			totalLength += s.getLength();
			maxRadius = Math.max(maxRadius, Math.max(s.getForeRadius(), s.getAftRadius()));
			s = s.getNextSymmetricComponent();
		}
		return (maxRadius > 1e-9) ? totalLength / (2 * maxRadius) : 10;
	}

	private boolean isTube = false;
	private double cnaCache = Double.NaN;
	private double cpCache = Double.NaN;

	/**
	 * Calculates the non-axial forces produced by a symmetric component (normal and
	 * side forces, pitch, yaw and roll moments, CP position, CNa).
	 * <p>
	 * This method uses the Barrowman method for CP and CNa calculation and the
	 * extension presented by Galejs for the effect of body lift. Following
	 * Jorgensen (NASA TR R-474), the potential term acts at the Barrowman CP and
	 * the viscous crossflow term at the planform centroid, and the component CP is
	 * their normal-force-weighted mean at every Mach number. Supersonically, the potential
	 * term of a pointed nose includes the lift its flow field carries onto the cylinder
	 * behind it ({@link NoseCylinderSupersonicLift}).
	 */
	@Override
	public void calculateNonaxialForces(FlightConditions conditions, Transformation transform,
			AerodynamicForces forces, WarningSet warnings) {

		// Pre-calculate and store the Mach-invariant results
		if (Double.isNaN(cnaCache)) {
			final double r0 = foreRadius;
			final double r1 = aftRadius;

			if (MathUtil.equals(r0, r1)) {
				isTube = true;
				cnaCache = 0;
			} else {
				isTube = false;

				final double A0 = Math.PI * pow2(r0);
				final double A1 = Math.PI * pow2(r1);

				cnaCache = 2 * (A1 - A0);
				cpCache = (length * A1 - fullVolume) / (A1 - A0);
			}
		}

		double mach = conditions.getMach();
		CoordinateIF cp;

		if (isTube) {
			// A cylinder has no potential (area-change) normal force, only the
			// viscous crossflow term, which grows as sin^2(alpha) and so adds no
			// CNa at alpha -> 0 (Galejs; Jorgensen NASA TR R-474).
			cp = getLiftCP(conditions, warnings);
		} else {
			// At supersonic speeds (M ≥ 1.3), contracting transitions (boattails,
			// boat-tails) have cnaCache < 0 — a destabilising contribution from
			// Barrowman's area-change formula.  In practice these components sit in
			// the wake of the fins at the aft end of the rocket; the simple
			// potential-flow result is unreliable there and produces a spurious
			// forward CP shift.  RASAero II ignores boattail CNa for stability in
			// this regime.  We do the same: blend the weight to zero through the
			// same transonic band used for body lift (M 0.8 → 1.3).
			double effectiveCna = cnaCache;
			if (cnaCache < 0 && mach > STABILITY_BLEND_LOW) {
				double t = (mach - STABILITY_BLEND_LOW) / (STABILITY_BLEND_HIGH - STABILITY_BLEND_LOW);
				t = Math.min(1.0, t);
				double w = t * t * (3 - 2 * t); // cubic Hermite smoothstep, 0→1
				effectiveCna = cnaCache * (1.0 - w); // fade destabilising CNa to zero
			}

			double potentialCP = cpCache;
			if (!Double.isNaN(noseFineness) && mach > NOSE_CYLINDER_BLEND_LOW) {
				// Supersonic lift carried onto the cylinder behind the nose, DATCOM 4.2.1.1-21
				// and 4.2.2.1-23, faded in above M 1 so CNa and CP stay C1 in Mach
				double beta = Math.sqrt(mach * mach - 1);
				double noseAfterbodyRatio = Math.min(noseAfterbodyLength() / length,
						NoseCylinderSupersonicLift.MAX_AFTERBODY_RATIO);
				double noseCylinderLength = length * (1 + noseAfterbodyRatio);
				double[] chart = NoseCylinderSupersonicLift.evaluate(beta, noseFineness,
						noseAfterbodyRatio, coneNose, cpCache / noseCylinderLength);
				double w = smoothstep((mach - NOSE_CYLINDER_BLEND_LOW)
						/ (NOSE_CYLINDER_BLEND_HIGH - NOSE_CYLINDER_BLEND_LOW));
				double ratio = 1 + w * (chart[0] / 2 - 1);
				potentialCP = ((1 - w) * cpCache + w * chart[0] / 2 * chart[1] * noseCylinderLength) / ratio;
				effectiveCna = cnaCache * ratio;
			}

			cp = new Coordinate(potentialCP, 0, 0, effectiveCna * conditions.getSincAOA() /
					conditions.getRefArea()).average(getLiftCP(conditions, warnings));
		}

		// Phase 4d: Defensive NaN/Inf guard on CP
		if (cp == null || Double.isNaN(cp.getX()) || Double.isInfinite(cp.getX())) {
			cp = new Coordinate(0, 0, 0, 0);
		}

		forces.setCP(cp);
		double cn = forces.getCP().getWeight() * conditions.getAOA();
		double cm = cn * cp.getX() / conditions.getRefLength();

		// Phase 4d: Clamp NaN/Inf in computed forces
		forces.setCN(Double.isFinite(cn) ? cn : 0);
		forces.setCm(Double.isFinite(cm) ? cm : 0);
		forces.setCroll(0);
		forces.setCrollDamp(0);
		forces.setCrollForce(0);
		forces.setCside(0);
		forces.setCyaw(0);

		// Phase 4e: Tiered model validity warnings (Mach-based only;
		// high-AoA warning is omitted here because it fires every step during
		// normal tumbling and creates unexpected SIM_WARN flight events)
		if (mach > MACH_REDUCED_CONFIDENCE) {
			warnings.add(Warning.HYPERSONIC_EXTREME);
		} else if (mach > MACH_FULL_CONFIDENCE) {
			warnings.add(Warning.HYPERSONIC);
		}

	}

	/**
	 * Returns the crossflow drag coefficient Cd_c for a circular cylinder at the
	 * given crossflow Mach number, based on Jorgensen (NASA TR R-474, 1977).
	 * <p>
	 * Crossflow Mach is defined as M_crossflow = M * sin(alpha), where alpha is
	 * the angle of attack. At low M_crossflow, Cd_c = 1.2. It peaks transonically
	 * and settles to 1.33 at supersonic crossflow Mach (see crossflowCdcInterpolator).
	 *
	 * @param crossflowMach the crossflow Mach number (M * sin(alpha))
	 * @return the crossflow drag coefficient Cd_c
	 */
	public static double getCrossflowDragCoefficient(double crossflowMach) {
		if (crossflowMach <= 0.0) {
			return SUBSONIC_CDC;
		}
		if (crossflowMach >= 5.0) {
			return HYPERSONIC_CDC;
		}
		return crossflowCdcInterpolator.getValue(crossflowMach);
	}

	/**
	 * Calculate the viscous crossflow body lift: Galejs' K * (A_plan/A_ref) * sin^2(alpha)
	 * subsonically, Jorgensen's eta * Cd_c(M sin alpha) * (A_plan/A_ref) * sin^2(alpha)
	 * (NASA TR R-474 Eq. 1) supersonically, acting at the planform centroid.
	 */
	protected CoordinateIF getLiftCP(FlightConditions conditions, WarningSet warnings) {

		/*
		 * Without this extra multiplier the rocket may become unstable at apogee
		 * when turning around, and begin oscillating horizontally. During the flight
		 * of the rocket this has no effect. It is effective only when AOA > 45 deg
		 * and the velocity is less than 15 m/s.
		 *
		 * TODO: MEDIUM: This causes an anomaly to the flight results with the CP
		 * jumping at apogee
		 */
		double mul = 1;
		if ((conditions.getMach() < 0.05) && (conditions.getAOA() > Math.PI / 4)) {
			mul = pow2(conditions.getMach() / 0.05);
		}

		double k = getCrossflowLiftFactor(conditions.getMach(), conditions.getSinAOA());

		return new Coordinate(planformCenter, 0, 0, mul * k * planformArea / conditions.getRefArea() *
				conditions.getSinAOA() * conditions.getSincAOA()); // sin(aoa)^2 / aoa
	}

	/**
	 * Crossflow lift factor multiplying (A_plan/A_ref) sin^2(alpha).
	 * <p>
	 * Up to M 0.8 this is upstream OpenRocket's Galejs constant K = 1.1. From
	 * M 1.2 it is Jorgensen's eta * Cd_c(M sin alpha) (NASA TR R-474), which holds
	 * at all supersonic Mach numbers. A cubic smoothstep joins the two C1-continuously.
	 *
	 * @param mach   freestream Mach number
	 * @param sinAoa sine of the angle of attack
	 * @return crossflow lift factor
	 */
	double getCrossflowLiftFactor(double mach, double sinAoa) {
		if (mach <= CROSSFLOW_BLEND_LOW) {
			return BODY_LIFT_K;
		}
		double jorgensen = jorgensenEta * getCrossflowDragCoefficient(mach * Math.abs(sinAoa));
		if (mach >= CROSSFLOW_BLEND_HIGH) {
			return jorgensen;
		}
		double t = (mach - CROSSFLOW_BLEND_LOW) / (CROSSFLOW_BLEND_HIGH - CROSSFLOW_BLEND_LOW);
		double w = t * t * (3 - 2 * t); // cubic Hermite smoothstep, C1-continuous
		return (1.0 - w) * BODY_LIFT_K + w * jorgensen;
	}

	@Override
	public double calculateFrictionCD(FlightConditions conditions, double componentCf, WarningSet warningSet) {
		double refArea = conditions.getRefArea();
		if (!Double.isFinite(wetArea) || !Double.isFinite(componentCf) || refArea < 1e-12) {
			return 0;
		}
		return componentCf * wetArea / refArea;
	}

	/**
	 * Pressure drag of this component with no boundary layer ahead of it. In a rocket the
	 * drag calculator passes the boundary-layer run instead
	 * ({@link #calculatePressureCD(FlightConditions, double, double, WarningSet, double)}).
	 */
	@Override
	public double calculatePressureCD(FlightConditions conditions,
			double stagnationCD, double baseCD, WarningSet warnings) {
		return calculatePressureCD(conditions, stagnationCD, baseCD, warnings, 0);
	}

	/**
	 * Pressure drag of this component.
	 *
	 * @param boundaryLayerRun run length (m) of the boundary layer from the front of the
	 *                         body to this component's fore face; a shoulder, flare or step
	 *                         face is immersed in that boundary layer
	 */
	public double calculatePressureCD(FlightConditions conditions,
			double stagnationCD, double baseCD, WarningSet warnings, double boundaryLayerRun) {

		double cd;

		// Check for simple cases first
		if (MathUtil.equals(foreRadius, aftRadius)) {
			cd = 0;
		} else if (length < 0.001) {
			if (foreRadius < aftRadius) {
				cd = immersedStepCD(conditions, stagnationCD, boundaryLayerRun) * frontalArea / conditions.getRefArea();
			} else {
				cd = baseCD * frontalArea / conditions.getRefArea();
			}
		} else if (aftRadius < foreRadius) {
			// The separated part of the boattail carries the base pressure
			cd = baseCD * frontalArea / conditions.getRefArea() * (1 - boattailAttachedFraction(conditions.getMach()));
			cd += afterbodyWaveCD(conditions);
		} else {
			// Nose cones and expanding transitions (shoulders, flares). An expanding
			// transition is a concave turn into the flow: it compresses the flow
			// through an oblique/conical shock exactly as a nose does, so both use
			// the same pressure-drag curve, applied to the annulus area.
			cd = calculateExpandingPressureCD(conditions, boundaryLayerRun);
		}

		// Forward-facing steps onto this component are charged once, as stagnation
		// pressure on the step annulus, by BarrowmanDragCalculator.calculatePressureCD.
		return Double.isFinite(cd) ? cd : 0;
	}

	/**
	 * Share of a contracting transition with attached flow. Subsonically upstream's: 1 at a fineness
	 * length / (d_fore - d_aft) of 3 or more, 0 at 1 or less, linear in between. In supersonic flow the
	 * contraction starts with an expansion and stays attached up to 15 deg (fineness 1.87), the steepest
	 * boattail of Love's base-pressure data (NACA RM L53C02), as in {@link BoattailBasePressure}; 0 at
	 * fineness 1 as before. Joined over M 0.9-1.2 ({@link AblationConfig#eulerBoattailDrag}).
	 */
	private double boattailAttachedFraction(double mach) {
		double subsonic = MathUtil.clamp((fineness - 1) / 2, 0, 1);
		if (!AblationConfig.eulerBoattailDrag || mach <= 0.9) {
			return subsonic;
		}
		double supersonic = MathUtil.clamp((fineness - 1) / (ATTACHED_BOATTAIL_FINENESS - 1), 0, 1);
		return subsonic + smoothstep(MathUtil.clamp((mach - 0.9) / 0.3, 0, 1)) * (supersonic - subsonic);
	}

	/**
	 * Wave drag of a contracting transition whose flow stays attached, referenced to the
	 * reference area ({@link AfterbodyWaveDrag}; {@link AblationConfig#afterbodyWaveDrag}).
	 * <p>
	 * The upstream boattail charge above takes the flow as attached (no pressure drag) at a
	 * fineness length / (d_fore - d_aft) of 3 or more and as fully separated (the base drag on the
	 * annulus) at 1 or less, linearly in between. With attached flow the contraction is an
	 * expansion in supersonic flow and carries wave drag, which the subsonic attached-flow charge
	 * of zero leaves out: the NACA RM-10's parabolic afterbody (fineness 12) has 0.020-0.023 of
	 * pressure drag on the body frontal area at M 1.5-2 (Evans, NACA Report 1160, Fig. 6: forebody
	 * pressure drag 0.042-0.045, half of it the nose's). The wave drag is weighted by the same
	 * attached fraction ({@link #boattailAttachedFraction}), so the charge stays continuous in
	 * the geometry; steep boattails (fineness 1 or less) are unchanged.
	 */
	private double afterbodyWaveCD(FlightConditions conditions) {
		if (!AblationConfig.afterbodyWaveDrag || !(fineness > 1) || length < 0.001) {
			return 0;
		}
		double mach = conditions.getMach();
		if (mach < 0.8) {
			return 0;
		}
		AfterbodyWaveDrag wave = afterbodyWave;
		if (wave == null || wave.isEulerCorrected() != AblationConfig.eulerBoattailDrag) {
			wave = new AfterbodyWaveDrag(symmetricComponent);
			afterbodyWave = wave;
		}
		double weight = boattailAttachedFraction(mach);
		double refArea = conditions.getRefArea();
		double cd = weight * wave.dragArea(mach) / refArea;
		return Double.isFinite(cd) && refArea > 1e-12 ? Math.max(cd, 0) : 0;
	}

	/**
	 * Stagnation drag coefficient of a zero-length expanding step (a disk face), on its
	 * annulus area, with the face immersed in the boundary layer of the body ahead of it
	 * ({@link BarrowmanDragCalculator#immersedFaceCD}).
	 */
	private double immersedStepCD(FlightConditions conditions, double stagnationCD, double boundaryLayerRun) {
		if (foreRadius <= 1e-6) {
			return stagnationCD;
		}
		return BarrowmanDragCalculator.immersedFaceCD((m, t) -> BarrowmanCalculator.calculateStagnationCD(m),
				foreRadius, aftRadius, boundaryLayerRun, conditions.getMach(),
				conditions.getAtmosphericConditions().getTemperature(), conditions);
	}

	/**
	 * Pressure drag of a nose cone or expanding transition referenced to the
	 * vehicle reference area. A flare sits downstream of the nose, so when the
	 * supersonic shock pre-pass is available its curve is evaluated at the local
	 * Mach number upstream of the flare and rescaled by the local dynamic pressure.
	 * A shoulder or flare also rises out of the boundary layer of the body ahead of it,
	 * so its lower part sees the reduced dynamic pressure and Mach number of the
	 * boundary-layer flow ({@link BarrowmanDragCalculator#immersedFaceCD}). For a
	 * fin-can shoulder a few millimetres high this is most of the face; for a flare much
	 * taller than the boundary layer it is a small correction.
	 */
	private double calculateExpandingPressureCD(FlightConditions conditions, double boundaryLayerRun) {
		double refArea = conditions.getRefArea();
		if (refArea < 1e-12 || !Double.isFinite(frontalArea)) {
			return 0;
		}
		double mach = conditions.getMach();
		double ambientTemperature = conditions.getAtmosphericConditions().getTemperature();
		double qRatio = 1.0;
		if (foreRadius > 1e-6 && shockGeometry != null && shockGeometry.isSupersonic()) {
			ShockGeometry.LocalConditions local = shockGeometry.getConditionsAt(
					componentAbsoluteX - 1e-3 * Math.max(length, 1e-3));
			if (local != null && local.localMach > 0 && Double.isFinite(local.localMach)
					&& Double.isFinite(local.dynamicPressureRatio)) {
				mach = local.localMach;
				qRatio = local.dynamicPressureRatio;
				ambientTemperature *= local.temperatureRatio;
			}
		}
		PressureDragCurve curve = getPressureDragCurve();
		double interpCd;
		if (foreRadius > 1e-6) {
			interpCd = BarrowmanDragCalculator.immersedFaceCD(curve::getValue, foreRadius, aftRadius,
					boundaryLayerRun, mach, ambientTemperature, conditions);
		} else {
			interpCd = curve.getValue(mach, ambientTemperature);
		}
		if (!Double.isFinite(interpCd)) {
			return 0;
		}
		interpCd = bluntedNoseCD(interpCd, mach);
		return interpCd * qRatio * frontalArea / refArea;
	}

	/**
	 * Pressure drag of a nose with a stated spherical tip, on the nose base area: the sharp-nose
	 * value on the area outside the cap plus a hemispherical cap on the cap's base area,
	 * C_D = C_D,sharp (1 - b^2) + C_D,cap b^2 with b = r_n / R (the area-weighted blunt-nose
	 * build-up of Fleeman, Tactical Missile Design, Ch. 2). The cap is modified Newtonian
	 * (Lees 1955; Anderson, Hypersonic and High-Temperature Gas Dynamics, Sec. 3.3):
	 * C_D,cap = Cp_max / 2 for a hemisphere, Cp_max the Rayleigh pitot stagnation coefficient.
	 * Subsonically a faired cap recovers its suction, so the cap term is blended in by a
	 * smoothstep over M 0.8-1.0 and is zero below. An unknown or zero radius returns the sharp
	 * value unchanged.
	 */
	private double bluntedNoseCD(double sharpCd, double mach) {
		if (Double.isNaN(bluntTipRadius) || bluntTipRadius <= 0 || foreRadius > 1e-6 || aftRadius <= 1e-9) {
			return sharpCd;
		}
		double b2 = pow2(Math.min(bluntTipRadius / aftRadius, 1.0));
		double cap = 0;
		if (mach > 0.8) {
			double x = Math.min((mach - 0.8) / 0.2, 1.0);
			// calculateStagnationCD is 0.85 Cp_max (a flat face); the Newtonian cap needs Cp_max.
			cap = x * x * (3 - 2 * x) * BarrowmanDragCalculator.calculateStagnationCD(Math.max(mach, 1.0)) / 0.85 / 2;
		}
		return sharpCd * (1 - b2) + cap * b2;
	}

	/*
	 * Experimental values of pressure drag for different nose cone shapes with a
	 * fineness ratio of 3. The data is taken from 'Collection of Zero-Lift Drag Data on
	 * Bodies of Revolution from Free-Flight Investigations', NASA TR-R-100, NTRS
	 * 19630004995,
	 * page 16.
	 *
	 * This data is extrapolated for other fineness ratios.
	 */

	// Format: array of {Mach numbers}, array of {Cd values}
	private static final LinearInterpolator ellipsoidInterpolator = new LinearInterpolator(
			new double[] { 1.2, 1.25, 1.3, 1.4, 1.6, 2.0, 2.4 },
			new double[] { 0.110, 0.128, 0.140, 0.148, 0.152, 0.159, 0.162 /* constant */ });
	private static final LinearInterpolator x14Interpolator = new LinearInterpolator(
			new double[] { 1.2, 1.3, 1.4, 1.6, 1.8, 2.2, 2.6, 3.0, 3.6 },
			new double[] { 0.140, 0.156, 0.169, 0.192, 0.206, 0.227, 0.241, 0.249, 0.252 });
	private static final LinearInterpolator x12Interpolator = new LinearInterpolator(
			new double[] { 0.925, 0.95, 1.0, 1.05, 1.1, 1.2, 1.3, 1.7, 2.0 },
			new double[] { 0, 0.014, 0.050, 0.060, 0.059, 0.081, 0.084, 0.085, 0.078 });
	private static final LinearInterpolator x34Interpolator = new LinearInterpolator(
			new double[] { 0.8, 0.9, 1.0, 1.06, 1.2, 1.4, 1.6, 2.0, 2.8, 3.4 },
			new double[] { 0, 0.015, 0.078, 0.121, 0.110, 0.098, 0.090, 0.084, 0.078, 0.074 });
	private static final LinearInterpolator vonKarmanInterpolator = new LinearInterpolator(
			new double[] { 0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.4, 1.6, 2.0, 3.0 },
			new double[] { 0, 0.010, 0.027, 0.055, 0.070, 0.081, 0.095, 0.097, 0.091, 0.083 });
	private static final LinearInterpolator lvHaackInterpolator = new LinearInterpolator(
			new double[] { 0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.4, 1.6, 2.0 },
			new double[] { 0, 0.010, 0.024, 0.066, 0.084, 0.100, 0.114, 0.117, 0.113 });
	private static final LinearInterpolator parabolicInterpolator = new LinearInterpolator(
			new double[] { 0.95, 0.975, 1.0, 1.05, 1.1, 1.2, 1.4, 1.7 },
			new double[] { 0, 0.016, 0.041, 0.092, 0.109, 0.119, 0.113, 0.108 });
	private static final LinearInterpolator parabolic12Interpolator = new LinearInterpolator(
			new double[] { 0.8, 0.9, 0.95, 1.0, 1.05, 1.1, 1.3, 1.5, 1.8 },
			new double[] { 0, 0.016, 0.042, 0.100, 0.126, 0.125, 0.100, 0.090, 0.088 });
	private static final LinearInterpolator parabolic34Interpolator = new LinearInterpolator(
			new double[] { 0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.4, 1.7 },
			new double[] { 0, 0.023, 0.073, 0.098, 0.107, 0.106, 0.089, 0.082 });
	private static final LinearInterpolator bluntInterpolator = new LinearInterpolator();
	static {
		for (double m = 0; m < 3; m += 0.05)
			bluntInterpolator.addPoint(m, BarrowmanCalculator.calculateStagnationCD(m));
	}

	/**
	 * Pressure-drag curve of a nose or expanding transition, referenced to its
	 * frontal (annulus) area. The Modified Newtonian share is kept separate from
	 * the tabulated part because its Cp_max depends on the ambient temperature
	 * (vibrational gamma), which is only known when the curve is evaluated.
	 * Instances are immutable once built and shared between threads via the cache.
	 */
	private static final class PressureDragCurve {
		private final LinearInterpolator base;
		private final LinearInterpolator newtonianWeight;
		private final double newtonianIntegral;

		PressureDragCurve(LinearInterpolator base, LinearInterpolator newtonianWeight,
				double newtonianIntegral) {
			this.base = base;
			this.newtonianWeight = newtonianWeight;
			this.newtonianIntegral = newtonianIntegral;
		}

		double getValue(double mach, double ambientTemperature) {
			double cd = base.getValue(mach);
			double w = newtonianWeight.getValue(mach);
			if (w > 0) {
				cd += w * newtonianIntegral * calculateNewtonianCpMax(mach, ambientTemperature);
			}
			return cd;
		}
	}

	/**
	 * Cache key: the exact bits of every input the curve build reads (the shape and
	 * clipping, and the shape parameter, fineness, length, fore and aft radius, frontal
	 * area, tip half angle, base slope sinphi and the sampled profile radii).
	 * <p>
	 * The key used to be the normalised profile quantised to 1e-9, but the build works on
	 * the dimensional values, so two nearly identical (or similar but differently sized)
	 * noses shared whichever curve was built first, and a flight's results depended on what
	 * had been evaluated before it in the same JVM (and, with simulations running in
	 * parallel, on thread timing). With every input in the key a cached curve is bit for bit
	 * the curve this component would build itself.
	 */
	private static final class CurveKey {
		private final Transition.Shape shape;
		private final boolean clipped;
		private final long[] bits;
		private final int hash;

		CurveKey(Transition.Shape shape, boolean clipped, double[] values, double[] profile) {
			this.shape = shape;
			this.clipped = clipped;
			int n = values.length + (profile == null ? 0 : profile.length);
			this.bits = new long[n + 1];
			int i = 0;
			for (double v : values) {
				bits[i++] = Double.doubleToRawLongBits(v);
			}
			if (profile != null) {
				for (double v : profile) {
					bits[i++] = Double.doubleToRawLongBits(v);
				}
			}
			// Distinguishes a null profile from an empty one
			bits[n] = profile == null ? -1 : profile.length;
			this.hash = 31 * (31 * Objects.hashCode(shape) + Boolean.hashCode(clipped)) + Arrays.hashCode(bits);
		}

		@Override
		public boolean equals(Object o) {
			if (this == o) {
				return true;
			}
			if (!(o instanceof CurveKey)) {
				return false;
			}
			CurveKey k = (CurveKey) o;
			return hash == k.hash && shape == k.shape && clipped == k.clipped && Arrays.equals(bits, k.bits);
		}

		@Override
		public int hashCode() {
			return hash;
		}
	}

	// Scratch state used only while a curve is being built
	private LinearInterpolator interpolator = null;
	private LinearInterpolator newtonianWeight = null;
	private PressureDragCurve pressureDragCurve = null;

	private PressureDragCurve getPressureDragCurve() {
		if (pressureDragCurve == null) {
			CurveKey key = new CurveKey(shape, clipped, new double[] { param, fineness, length, foreRadius,
					aftRadius, frontalArea, tipHalfAngle, sinphi, AblationConfig.eulerNoseDrag ? 1 : 0 }, profileRadius);
			PressureDragCurve curve = CURVE_CACHE.get(key);
			if (curve == null) {
				curve = buildPressureDragCurve();
				if (CURVE_CACHE.size() >= CURVE_CACHE_LIMIT) {
					CURVE_CACHE.clear();
				}
				PressureDragCurve existing = CURVE_CACHE.putIfAbsent(key, curve);
				if (existing != null) {
					curve = existing;
				}
			}
			pressureDragCurve = curve;
		}
		return pressureDragCurve;
	}

	private PressureDragCurve buildPressureDragCurve() {
		interpolator = new LinearInterpolator();
		newtonianWeight = new LinearInterpolator();
		newtonianWeight.addPoint(0, 0);
		double newtonianIntegral = calculateNewtonianIntegral();

		calculateNoseInterpolator();
		if (AblationConfig.eulerNoseDrag && foreRadius <= 1e-6) {
			applyEulerNoseDrag();
		}

		PressureDragCurve curve = new PressureDragCurve(interpolator, newtonianWeight, newtonianIntegral);
		interpolator = null;
		newtonianWeight = null;
		return curve;
	}

	/**
	 * Replaces the curve of a nose cone (a pointed or rounded tip on the axis) above M 0.8 by the Euler
	 * solutions of {@link NoseWaveDragTable}, handing over from the subsonic curve across M 0.8-0.95. Flares and shoulders are not noses: the
	 * flow reaches them along a body, and they keep their own curve.
	 */
	private void applyEulerNoseDrag() {
		LinearInterpolator previous = interpolator;
		LinearInterpolator curve = new LinearInterpolator();
		for (double m : previous.getXPoints()) {
			if (m < EULER_BLEND_LOW) {
				curve.addPoint(m, previous.getValue(m));
			}
		}
		for (int i = 0; i <= 10; i++) {
			double m = EULER_BLEND_LOW + (EULER_BLEND_HIGH - EULER_BLEND_LOW) * i / 10;
			double w = smoothstep(i / 10.0);
			curve.addPoint(m, (1 - w) * previous.getValue(m)
					+ w * NoseWaveDragTable.dragCoefficient(shape, param, fineness, m));
		}
		for (double m = EULER_BLEND_HIGH + 0.01; m <= MAX_SUPERSONIC_MACH + 0.001; m += m < 1.5 ? 0.01 : 0.05) {
			curve.addPoint(m, NoseWaveDragTable.dragCoefficient(shape, param, fineness, m));
		}
		interpolator = curve;
		newtonianWeight = new LinearInterpolator();
		newtonianWeight.addPoint(0, 0);
	}

	/**
	 * Fill 'interpolator' (and 'newtonianWeight') with the pressure drag
	 * coefficient as a function of Mach number.
	 * <p>
	 * For conical and ogive shapes, uses physics-based analytical methods:
	 * Taylor-Maccoll (cone) or the shock-expansion strip march (ogive) for
	 * supersonic, blended with empirical transonic polynomials in the M 1.3-1.5 range.
	 * <p>
	 * Power, parabolic and Haack shapes use the NASA TR-R-100 tables (interpolated
	 * in the shape parameter and extrapolated for fineness ratio) up to M 1.3 and
	 * blend into the strip march on the actual profile by M 1.5, so the result is
	 * continuous in the shape parameter. Ellipsoids and tangent ogives keep their
	 * tables and are extended with the strip march beyond the last table point;
	 * ogives between param 0.75 and 1 blend the tangent and secant curves
	 * ({@link #buildOgiveCurve}).
	 * <p>
	 * Finally, as in upstream OpenRocket, if the first data points are non-zero,
	 * the subsonic region is interpolated in the form Cd = a*M^b + Cd(M=0).
	 */
	@SuppressWarnings("null")
	private void calculateNoseInterpolator() {
		LinearInterpolator int1 = null, int2 = null;
		double p = 0;

		switch (shape) {
			case CONICAL:
				buildAnalyticalWaveDragCurve(calculateTransonicInterpolator(0, sinphi), true);
				break;

			case OGIVE:
				buildOgiveCurve();
				break;

			case ELLIPSOID:
				int1 = ellipsoidInterpolator;
				break;

			case POWER:
				if (param <= 0.25) {
					int1 = bluntInterpolator;
					int2 = x14Interpolator;
					p = param * 4;
				} else if (param <= 0.5) {
					int1 = x14Interpolator;
					int2 = x12Interpolator;
					p = (param - 0.25) * 4;
				} else if (param <= 0.75) {
					int1 = x12Interpolator;
					int2 = x34Interpolator;
					p = (param - 0.5) * 4;
				} else {
					int1 = x34Interpolator;
					int2 = calculateTransonicInterpolator(0, 1 / MathUtil.safeSqrt(1 + 4 * pow2(fineness)));
					p = (param - 0.75) * 4;
				}
				break;

			case PARABOLIC:
				if (param <= 0.5) {
					int1 = calculateTransonicInterpolator(0, 1 / MathUtil.safeSqrt(1 + 4 * pow2(fineness)));
					int2 = parabolic12Interpolator;
					p = param * 2;
				} else if (param <= 0.75) {
					int1 = parabolic12Interpolator;
					int2 = parabolic34Interpolator;
					p = (param - 0.5) * 4;
				} else {
					int1 = parabolic34Interpolator;
					int2 = parabolicInterpolator;
					p = (param - 0.75) * 4;
				}
				break;

			case HAACK:
				int1 = vonKarmanInterpolator;
				int2 = lvHaackInterpolator;
				p = param * 3;
				break;

			default:
				throw new UnsupportedOperationException("Unknown transition shape: " + shape);
		}

		if (shape != Transition.Shape.CONICAL && shape != Transition.Shape.OGIVE) {
			if (p < 0 || p > 1.00001) {
				throw new BugException("Inconsistent parameter value p=" + p + " shape=" + shape);
			}

			// Check for parameterized shape and interpolate if necessary
			if (int2 != null) {
				LinearInterpolator int3 = new LinearInterpolator();
				for (double m : int1.getXPoints()) {
					int3.addPoint(m, p * int2.getValue(m) + (1 - p) * int1.getValue(m));
				}
				for (double m : int2.getXPoints()) {
					int3.addPoint(m, p * int2.getValue(m) + (1 - p) * int1.getValue(m));
				}
				int1 = int3;
			}

			if (shape == Transition.Shape.ELLIPSOID) {
				addFinenessScaledReferenceCurve(int1);
				extendWithShockExpansion();
			} else {
				// The TR-R-100 tables only exist at a few shape parameters, and their
				// supersonic tails do not scale with fineness the way wave drag does.
				// Hand over to the strip march on the real profile (which is continuous
				// in the shape parameter and valid to hypersonic Mach) by M 1.5.
				buildAnalyticalWaveDragCurve(finenessScaledCurve(int1), false);
			}
		}

		addSubsonicPowerLaw();
	}

	private void addFinenessScaledReferenceCurve(LinearInterpolator referenceCurve) {
		LinearInterpolator scaled = finenessScaledCurve(referenceCurve);
		for (double m : scaled.getXPoints()) {
			interpolator.addPoint(m, scaled.getValue(m));
		}
	}

	/**
	 * Extrapolate a fineness-ratio-3 reference curve to this component's fineness,
	 * as upstream OpenRocket does.
	 */
	private LinearInterpolator finenessScaledCurve(LinearInterpolator referenceCurve) {
		LinearInterpolator scaled = new LinearInterpolator();
		double log4 = Math.log(fineness + 1) / Math.log(4);
		for (double m : referenceCurve.getXPoints()) {
			double stag = bluntInterpolator.getValue(m);
			scaled.addPoint(m, stag * Math.pow(referenceCurve.getValue(m) / stag, log4));
		}
		return scaled;
	}

	/**
	 * Ogive pressure-drag curve, continuous in the shape parameter.
	 * <p>
	 * Near-tangent ogives are badly under-predicted by upstream's sinphi-based transonic
	 * polynomial, whose anchor Cd(M 1) = sinphi vanishes with the base slope (tangent-ogive
	 * A52H28-style bodies). The fineness-scaled LV-Haack reference curve (NASA TR-R-100) is a
	 * much better proxy for that family, so the curve is the sinphi path below
	 * {@link #OGIVE_TANGENT_BLEND_START}, the LV-Haack path at the tangent ogive (param 1), and a
	 * smoothstep blend of the two complete curves (drag and Modified Newtonian weight) in
	 * between, so the result has no step in the parameter.
	 */
	private void buildOgiveCurve() {
		double w = smoothstep((param - OGIVE_TANGENT_BLEND_START) / (1.0 - OGIVE_TANGENT_BLEND_START));
		if (w <= 0) {
			buildAnalyticalWaveDragCurve(calculateTransonicInterpolator(param, sinphi), false);
			return;
		}
		if (w >= 1) {
			buildTangentOgiveCurve();
			return;
		}
		LinearInterpolator[] secant = captureCurve(() -> {
			buildAnalyticalWaveDragCurve(calculateTransonicInterpolator(param, sinphi), false);
			addSubsonicPowerLaw();
		});
		LinearInterpolator[] tangent = captureCurve(this::buildTangentOgiveCurve);
		for (int k = 0; k < 2; k++) {
			LinearInterpolator target = (k == 0) ? interpolator : newtonianWeight;
			for (LinearInterpolator source : new LinearInterpolator[] { secant[k], tangent[k] }) {
				for (double m : source.getXPoints()) {
					target.addPoint(m, (1 - w) * secant[k].getValue(m) + w * tangent[k].getValue(m));
				}
			}
		}
	}

	/**
	 * Radius of the expanding transition at x from its fore end: Transition.getRadius, or for a
	 * clipped profile (clip not NaN) the shape formula shifted by the exact clip length, which
	 * passes through the fore radius at x = 0 and the aft radius at x = length.
	 */
	private double profileRadiusAt(SymmetricComponent component, double clip, double x) {
		if (Double.isNaN(clip) || x >= length) {
			return component.getRadius(x);
		}
		return shape.getRadius(clip + x, aftRadius, clip + length, param);
	}

	/**
	 * Clip length of a clipped transition, the length c of the full shape (tip radius 0) cut away
	 * ahead of the fore end, so that radius(c) = foreRadius on a full shape of length c + length,
	 * solved by bisection to the resolution of double precision.
	 * <p>
	 * Transition solves the same equation to an absolute 0.1 mm in c (CLIP_PRECISION), which
	 * is ample for its geometry but leaves its profile off the fore radius by up to 0.1 mm times
	 * the slope there, and the clipped ELLIPSOID, POWER and HAACK shapes start steeply. The strip
	 * march samples the profile 1e-4 lengths behind the fore end, where such an error turned the
	 * first strip into a spurious step or dip: on a blunt ellipsoid nose (fuzz round 6, seed
	 * 13045112) the first strip angle came out 0 instead of 68 deg, the shock-expansion march
	 * started there from the undisturbed stream and met a 68.6 deg compression at the next
	 * strip, which it could follow isentropically only once the Prandtl-Meyer angle of the
	 * freestream exceeded 68.6 deg (M 4.225). The shock-expansion drag of the nose fell from 0.197
	 * to 0.036 in 0.01 of Mach there, and the rocket CD by 47 % over M 4.20-4.25.
	 *
	 * @return the clip length (m)
	 */
	static double exactClipLength(Transition.Shape shape, double param, double r1, double r2, double length) {
		double lo = 0;
		double hi = length;
		for (int n = 0; n < 60 && shape.getRadius(hi, r2, hi + length, param) < r1; n++) {
			lo = hi;
			hi *= 2;
		}
		for (int n = 0; n < 200; n++) {
			double mid = 0.5 * (lo + hi);
			if (!(mid > lo && mid < hi)) {
				break;
			}
			if (shape.getRadius(mid, r2, mid + length, param) > r1) {
				hi = mid;
			} else {
				lo = mid;
			}
		}
		return 0.5 * (lo + hi);
	}

	private void buildTangentOgiveCurve() {
		addFinenessScaledReferenceCurve(lvHaackInterpolator);
		extendWithShockExpansion();
	}

	/** Runs a curve builder on fresh scratch interpolators and returns {drag, Newtonian weight}. */
	private LinearInterpolator[] captureCurve(Runnable builder) {
		LinearInterpolator savedCurve = interpolator;
		LinearInterpolator savedWeight = newtonianWeight;
		interpolator = new LinearInterpolator();
		newtonianWeight = new LinearInterpolator();
		newtonianWeight.addPoint(0, 0);
		try {
			builder.run();
			return new LinearInterpolator[] { interpolator, newtonianWeight };
		} finally {
			interpolator = savedCurve;
			newtonianWeight = savedWeight;
		}
	}

	private static double smoothstep(double t) {
		double x = MathUtil.clamp(t, 0.0, 1.0);
		return x * x * (3.0 - 2.0 * x);
	}

	// ---- Phase 2A: Analytical wave drag methods ----

	/**
	 * Build the wave drag curve from an empirical transonic curve blended into
	 * a physics-based supersonic method.
	 * <p>
	 * Up to SUPERSONIC_BLEND_LOW: the empirical curve.
	 * SUPERSONIC_BLEND_LOW to SUPERSONIC_BLEND_HIGH: cubic Hermite blend (smoothstep).
	 * Above: Taylor-Maccoll (cone) or the shock-expansion strip march, handing
	 * over to Modified Newtonian theory between M 4 and 6.
	 *
	 * @param empirical empirical curve used up to the blend
	 * @param isCone    true for CONICAL (Taylor-Maccoll), false for the strip march
	 */
	private void buildAnalyticalWaveDragCurve(LinearInterpolator empirical, boolean isCone) {
		for (double m : empirical.getXPoints()) {
			if (m <= SUPERSONIC_BLEND_LOW + 0.001) {
				interpolator.addPoint(m, empirical.getValue(m));
			}
		}

		for (double m = SUPERSONIC_BLEND_LOW + 0.02; m <= MAX_SUPERSONIC_MACH + 0.001; m += 0.05) {
			// A cone keeps its exact (Taylor-Maccoll) surface pressure at every Mach: inviscid
			// conical flow has no Mach limit, and Modified Newtonian is 15-35% low on sharp
			// slender cones (Anderson, "Hypersonic and High-Temperature Gas Dynamics", 2006,
			// Ch. 3). Past detachment calculateConeSurfaceCp already takes the Newtonian
			// form, so the blend is kept for the shock-expansion shapes only.
			double wn = isCone ? 0 : newtonianBlendWeight(m);
			double analytical = 0;
			if (wn < 1) {
				analytical = isCone ? calculateConeTaylorMaccollCd(m) : calculateShockExpansionCd(m);
				// Clamp non-physical negative results: the strip march on a slender
				// tangent ogive can return slightly negative Cd near the detachment
				// Mach, where the aft expansion outweighs the tip compression.
				if (!Double.isFinite(analytical)) {
					analytical = 0;
				}
				analytical = Math.max(0, analytical);
			}

			double wa = 1;
			if (m <= SUPERSONIC_BLEND_HIGH) {
				double t = (m - SUPERSONIC_BLEND_LOW) / (SUPERSONIC_BLEND_HIGH - SUPERSONIC_BLEND_LOW);
				wa = t * t * (3 - 2 * t); // smoothstep
			}
			interpolator.addPoint(m, (1 - wa) * empirical.getValue(m) + wa * (1 - wn) * analytical);
			newtonianWeight.addPoint(m, wa * wn);
		}
	}

	/**
	 * Weight of Modified Newtonian theory in the analytical supersonic curve:
	 * 0 below NEWTONIAN_BLEND_LOW, 1 above NEWTONIAN_BLEND_HIGH, smoothstep between.
	 */
	private static double newtonianBlendWeight(double mach) {
		if (mach <= NEWTONIAN_BLEND_LOW) {
			return 0;
		}
		if (mach >= NEWTONIAN_BLEND_HIGH) {
			return 1;
		}
		double t = (mach - NEWTONIAN_BLEND_LOW) / (NEWTONIAN_BLEND_HIGH - NEWTONIAN_BLEND_LOW);
		return t * t * (3 - 2 * t);
	}

	/**
	 * Compute cone wave drag coefficient using the Taylor-Maccoll solution.
	 * For a cone at zero AoA, the drag coefficient referenced to base area
	 * equals the surface pressure coefficient. For a conical flare the same
	 * surface pressure acts on the annulus.
	 *
	 * @param mach freestream Mach number
	 * @return Cd referenced to frontalArea
	 */
	private double calculateConeTaylorMaccollCd(double mach) {
		if (mach <= 1.0 || tipHalfAngle <= 1e-6) {
			return 0;
		}
		return calculateConeSurfaceCp(mach, tipHalfAngle);
	}

	/**
	 * Surface pressure coefficient on a cone of the given half-angle.
	 * <p>
	 * Attached shock: Taylor-Maccoll. Detached shock: the stagnation (normal-shock
	 * pitot) Cp_max reached at a 90 degree face, approached with the Modified
	 * Newtonian sin^2 dependence (Lees 1955) re-anchored at the detachment angle
	 * so the result is continuous in both angle and Mach number.
	 *
	 * @param mach      freestream Mach number (&gt; 1)
	 * @param halfAngle cone half-angle (radians)
	 * @return surface pressure coefficient referenced to the free-stream dynamic pressure
	 */
	static double calculateConeSurfaceCp(double mach, double halfAngle) {
		if (mach <= 1.0 || halfAngle <= 1e-6) {
			return 0;
		}
		if (halfAngle < ConeTable.detachmentAngle(mach)) {
			// The weak conical shock is weaker than the planar shock of a wedge of the same
			// angle (three-dimensional relief), so wherever that wedge is attached the cone is
			// attached with a shock angle below the wedge's. For cones of a fraction of a degree
			// the weak root lies within the root-search tolerance of the Mach angle, and the
			// search reports a detached shock or lands on the strong root; linear theory is
			// exact in that limit.
			boolean wedgeAttached = halfAngle < ObliqueShockSolver.maxDeflectionAngle(mach, GAMMA);
			try {
				ObliqueShockSolver.ObliqueShockResult cone = ObliqueShockSolver.solveCone(mach, halfAngle, GAMMA);
				if (wedgeAttached
						&& cone.beta > ObliqueShockSolver.betaFromTheta(mach, halfAngle, GAMMA, true) + 1e-9) {
					return slenderConeCp(mach, halfAngle);
				}
				return 2.0 / (GAMMA * mach * mach) * (cone.pressureRatio - 1.0);
			} catch (IllegalArgumentException e) {
				if (wedgeAttached) {
					return slenderConeCp(mach, halfAngle);
				}
				// Within interpolation error of detachment: use the detached branch
			}
		}
		return calculateDetachedSurfaceCp(mach, halfAngle);
	}

	/**
	 * Linearised surface pressure coefficient of a slender cone,
	 * Cp = delta^2 (2 ln(2 / (beta delta)) - 1), beta = sqrt(M^2 - 1)
	 * (von K&aacute;rm&aacute;n &amp; Moore 1932; Ashley &amp; Landahl, "Aerodynamics of Wings and Bodies", 1965, Ch. 6).
	 * Within 2 % of Taylor-Maccoll at 2 degrees and M 2.
	 */
	static double slenderConeCp(double mach, double halfAngle) {
		double beta = Math.sqrt(Math.max(mach * mach - 1.0, 1e-12));
		double cp = halfAngle * halfAngle * (2.0 * Math.log(2.0 / (beta * halfAngle)) - 1.0);
		return Math.max(0.0, cp);
	}

	/**
	 * Surface Cp behind a detached shock: Cp(theta) = Cp_det + (Cp_max - Cp_det) *
	 * (sin^2 theta - sin^2 theta_det) / (1 - sin^2 theta_det), the Modified Newtonian
	 * sin^2 law (Lees 1955) re-anchored at the cone detachment point.
	 */
	private static double calculateDetachedSurfaceCp(double mach, double angle) {
		double cpDet = ConeTable.detachmentCp(mach);
		double cpMax = calculateCpMax(mach, GAMMA);
		return cpDet + (cpMax - cpDet) * detachedFraction(mach, angle);
	}

	/**
	 * Modified Newtonian fraction (sin^2 theta - sin^2 theta_det) / (1 - sin^2 theta_det) of the
	 * way from the cone detachment state to the stagnation point, 0 to 1.
	 */
	private static double detachedFraction(double mach, double angle) {
		double thetaDet = ConeTable.detachmentAngle(mach);
		double s2 = pow2(Math.sin(Math.min(angle, Math.PI / 2)));
		double s2d = pow2(Math.sin(thetaDet));
		return MathUtil.clamp((s2 - s2d) / Math.max(1 - s2d, 1e-9), 0, 1);
	}

	/**
	 * Surface state of a cone of the given half-angle behind its detached bow shock, for the
	 * surface march of {@link ShockGeometry}: {p / p_inf, p0 / p0_inf}.
	 * <p>
	 * The static pressure is that of {@link #calculateDetachedSurfaceCp}, the Modified
	 * Newtonian law re-anchored at the detachment point. The total pressure is carried between
	 * the same two exact states with the same fraction: the cone shock at detachment (where the
	 * attached Taylor-Maccoll solution ends) and the normal shock of the stagnation point (a 90
	 * deg face), interpolating the entropy rise, ln(p0 / p0_inf). At 90 deg the pressure is the
	 * Rayleigh pitot pressure and the surface Mach number zero, as at a stagnation point; at the
	 * detachment angle the state is the attached cone's.
	 * <p>
	 * ShockGeometry put the surface stream behind a detached nose shock through the full normal
	 * shock at every angle. At the detachment Mach number of the nose's equivalent cone the
	 * total pressure of the surface stream then jumped between the normal-shock and the
	 * cone-shock values, and with it the Mach number of the recovered stream along the body
	 * (blunt-truncated noses of 35-40 deg: 1.57 to 1.61 at M 1.66) and the CNa of the fins
	 * behind (fuzz round 6, seeds 13029003 and 19030287; fuzz round 4, 5022553 and 5037339). The
	 * detached shock grows from the attached one continuously, and so does its entropy layer,
	 * so the surface pressure is continuous through detachment (Vincenti &amp; Wagoner, NACA
	 * Report 1095, 1952, for the wedge), as the drag of this class already has it.
	 *
	 * @param mach      freestream Mach number (&gt; 1)
	 * @param halfAngle cone half-angle (rad), past detachment
	 * @return {surface static pressure / freestream static, total pressure / freestream total}
	 */
	public static double[] detachedConeSurface(double mach, double halfAngle) {
		double frac = detachedFraction(mach, halfAngle);
		double cp = calculateDetachedSurfaceCp(mach, halfAngle);
		double p0Det = ConeTable.detachmentTotalPressureRatio(mach);
		double p0Normal = NormalShockRelations.totalPressureRatio(mach, GAMMA);
		double p0 = Math.exp((1 - frac) * Math.log(p0Det) + frac * Math.log(p0Normal));
		return new double[] { 1 + 0.5 * GAMMA * mach * mach * cp, p0 };
	}

	/**
	 * Surface Cp on a curved profile at the given local inclination.
	 * <p>
	 * Behind a detached bow shock (blunt regions) the pressure follows Modified
	 * Newtonian theory, Cp = Cp_max sin^2(theta) (Lees 1955). Well below
	 * detachment it is the tangent-cone (Taylor-Maccoll) pressure. Unlike a sharp
	 * cone, a blunt profile does not carry the strong conical shock of its local
	 * inclination, so between BLUNT_BLEND_START * theta_det and theta_det the two
	 * are joined with a smoothstep, keeping Cp continuous in the inclination.
	 */
	private static double calculateTangentConeCp(double mach, double angle) {
		if (angle <= 1e-9) {
			return 0;
		}
		double newtonian = calculateCpMax(mach, GAMMA) * pow2(Math.sin(Math.min(angle, Math.PI / 2)));
		double thetaDet = ConeTable.detachmentAngle(mach);
		if (angle >= thetaDet) {
			return newtonian;
		}
		double cone = ConeTable.cp(mach, angle);
		double blendStart = BLUNT_BLEND_START * thetaDet;
		if (angle <= blendStart) {
			return cone;
		}
		double t = (angle - blendStart) / (thetaDet - blendStart);
		double w = t * t * (3 - 2 * t);
		return (1 - w) * cone + w * newtonian;
	}
	/**
	 * Compute the wave drag coefficient of an arbitrary axisymmetric profile with
	 * the second-order shock-expansion method for bodies of revolution
	 * (Syvertson &amp; Dennis, NACA Report 1328, 1957).
	 * <p>
	 * The profile is cut into strips clustered towards the tip (x = L (i/N)^2).
	 * The march starts from the Taylor-Maccoll cone solution at the first strip
	 * whose cone surface flow is supersonic (inclination below the sonic angle).
	 * At each later corner the flow turns isentropically (Prandtl-Meyer), and
	 * along each strip the pressure relaxes exponentially from its post-corner
	 * value towards the tangent-cone pressure of that strip, with the initial
	 * gradient given by Syvertson &amp; Dennis:
	 * <pre>
	 *   dp/ds_2 = (B2/r)(Ω1/Ω2 sinδ1 - sinδ2) + (B2/B1)(Ω1/Ω2) dp/ds_1
	 *   p = p_c - (p_c - p_2) exp(-η),  η = dp/ds_2 (s - s_2) / (p_c - p_2)
	 *   B = γ p M² / (2(M² - 1)),  Ω = A/A*(M)
	 * </pre>
	 * Strips ahead of the starting point (blunt tips, where the shock is detached
	 * or the cone surface flow subsonic) take the tangent-cone pressure. Results
	 * for the two candidate starting strips are weighted by where the sonic angle
	 * falls between their inclinations, so the drag is continuous in both Mach
	 * number and shape parameter.
	 * <p>
	 * The drag integral for an axisymmetric body is:
	 * Cd = 2 * integral(Cp * r * dr) / (R_aft^2 - R_fore^2)
	 *
	 * @param mach freestream Mach number
	 * @return Cd referenced to frontalArea
	 */
	private double calculateShockExpansionCd(double mach) {
		if (mach <= 1.0 || length < 0.001 || foreRadius >= aftRadius) {
			return 0;
		}

		final int N = SHOCK_EXPANSION_STRIPS;
		double[] x = new double[N + 1];
		double[] r = new double[N + 1];
		double[] angle = new double[N + 1];
		x[0] = 0;
		r[0] = foreRadius;
		angle[0] = Math.PI / 2;
		for (int i = 1; i <= N; i++) {
			double s = (double) i / N;
			x[i] = length * s * s;
			r[i] = profileRadius[i];
			angle[i] = Math.max(0, Math.atan2(r[i] - r[i - 1], x[i] - x[i - 1]));
		}

		final double thetaStart = ConeTable.sonicAngle(mach);
		int k = 1;
		while (k <= N && angle[k] >= thetaStart) {
			k++;
		}
		if (k > N) {
			return marchShockExpansion(mach, x, r, angle, N + 1);
		}

		double w = MathUtil.clamp((thetaStart - angle[k]) / Math.max(angle[k - 1] - angle[k], 1e-12), 0, 1);
		double cdStartK = marchShockExpansion(mach, x, r, angle, k);
		if (w >= 1 || k == N) {
			return cdStartK;
		}
		return w * cdStartK + (1 - w) * marchShockExpansion(mach, x, r, angle, k + 1);
	}

	/**
	 * Second-order shock-expansion march over the strips (x, r, angle) starting
	 * from the tangent-cone solution of strip 'start'; strips ahead of it take the
	 * tangent-cone pressure.
	 */
	private double marchShockExpansion(double mach, double[] x, double[] r, double[] angle, int start) {
		final int N = x.length - 1;
		final double gm1 = GAMMA - 1.0;
		final double qOverP = 0.5 * GAMMA * mach * mach;

		boolean marching = false;
		double localMach = mach;
		double p = 1;       // surface pressure / free-stream pressure at the end of the last strip
		double dpds = 0;    // surface pressure gradient at the end of the last strip (1/m)
		double p0 = 1;      // total pressure behind the shock / free-stream static pressure
		double cdIntegral = 0;

		for (int i = 1; i <= N; i++) {
			double cpLocal;
			if (i < start) {
				cpLocal = calculateTangentConeCp(mach, angle[i]);
			} else if (i == start) {
				cpLocal = calculateTangentConeCp(mach, angle[i]);
				p = 1 + qOverP * cpLocal;
				localMach = Math.max(ConeTable.surfaceMach(mach, angle[i]), 1.0 + 1e-6);
				p0 = p * Math.pow(1 + gm1 / 2 * localMach * localMach, GAMMA / gm1);
				dpds = 0;
				marching = true;
			} else if (!marching) {
				cpLocal = calculateTangentConeCp(mach, angle[i]);
			} else {
				// Isentropic turn at the corner between the previous strip and this one
				double m1 = localMach;
				double p1 = p;
				double m2 = m1;
				double p2 = p1;
				double turnAngle = angle[i - 1] - angle[i];
				if (Math.abs(turnAngle) > 1e-12) {
					double nu2 = PrandtlMeyerExpansion.nu(m1, GAMMA) + turnAngle;
					if (nu2 <= 1e-9) {
						marching = false;
					} else {
						m2 = PrandtlMeyerExpansion.machFromNu(
								Math.min(nu2, PrandtlMeyerExpansion.nuMax(GAMMA) - 1e-6), GAMMA);
						p2 = p0 / Math.pow(1 + gm1 / 2 * m2 * m2, GAMMA / gm1);
					}
				}

				if (!marching) {
					// The marched flow became subsonic: fall back to the tangent cone
					cpLocal = calculateTangentConeCp(mach, angle[i]);
				} else {
					double b1 = GAMMA * p1 * m1 * m1 / (2 * (m1 * m1 - 1));
					double b2 = GAMMA * p2 * m2 * m2 / (2 * (m2 * m2 - 1));
					double omegaRatio = areaRatio(m1) / areaRatio(m2);
					double grad2 = b2 / r[i - 1] * (omegaRatio * Math.sin(angle[i - 1]) - Math.sin(angle[i]))
							+ b2 / b1 * omegaRatio * dpds;

					double pc = 1 + qOverP * calculateTangentConeCp(mach, angle[i]);
					double delta = pc - p2;
					double ds = MathUtil.hypot(x[i] - x[i - 1], r[i] - r[i - 1]);
					double pEnd;
					double pMean;
					if (Math.abs(delta) > 1e-12 && grad2 * delta > 0) {
						double eta = grad2 * ds / delta;
						double decay = Math.exp(-eta);
						pEnd = pc - delta * decay;
						pMean = pc - delta * (1 - decay) / eta;
						dpds = grad2 * decay;
					} else {
						pEnd = p2;
						pMean = p2;
						dpds = 0;
					}

					double ratio = Math.pow(p0 / pEnd, gm1 / GAMMA);
					double mEnd = ratio > 1 ? Math.sqrt(2 / gm1 * (ratio - 1)) : 0;
					if (mEnd <= 1.0 || !Double.isFinite(mEnd)) {
						marching = false;
					} else {
						localMach = mEnd;
						p = pEnd;
					}
					cpLocal = (pMean - 1.0) / qOverP;
				}
			}

			double dr = r[i] - r[i - 1];
			if (dr > 0) {
				double rMid = 0.5 * (r[i] + r[i - 1]);
				cdIntegral += cpLocal * rMid * dr;
			}
		}

		double areaFactor = aftRadius * aftRadius - foreRadius * foreRadius;
		if (areaFactor < 1e-18) {
			return 0;
		}
		return 2.0 * cdIntegral / areaFactor;
	}

	/** Isentropic area ratio A/A* (the Ω of Syvertson &amp; Dennis). */
	private static double areaRatio(double mach) {
		double gm1 = GAMMA - 1.0;
		double gp1 = GAMMA + 1.0;
		return Math.pow(2 / gp1 * (1 + gm1 / 2 * mach * mach), gp1 / (2 * gm1)) / mach;
	}

	// ---- Phase 4a: Modified Newtonian theory ----

	/**
	 * Geometric part of the Modified Newtonian wave drag,
	 * <pre>
	 *   G = 2 * integral(sin²(theta) * r * dr) / (R_aft² - R_fore²)
	 * </pre>
	 * so that Cd = Cp_max * G (Cp = Cp_max * sin²(theta) on windward surfaces,
	 * zero in the shadow region). Lees, L. (1955), "Hypersonic Flow", Proc. 5th
	 * Int'l Aero Conf.; Anderson, "Hypersonic and High-Temperature Gas Dynamics", Ch. 3.
	 */
	private double calculateNewtonianIntegral() {
		if (length < 0.001 || foreRadius >= aftRadius) {
			return 0;
		}

		final int N = SHOCK_EXPANSION_STRIPS;
		double integral = 0;
		double xPrev = 0;
		double rPrev = foreRadius;

		for (int i = 1; i <= N; i++) {
			double s = (double) i / N;
			double x = length * s * s;
			double r = profileRadius[i];
			double dr = r - rPrev;
			if (dr > 0) {
				double sinTheta = Math.sin(Math.atan2(dr, x - xPrev));
				integral += sinTheta * sinTheta * 0.5 * (r + rPrev) * dr;
			}
			xPrev = x;
			rPrev = r;
		}

		double areaFactor = aftRadius * aftRadius - foreRadius * foreRadius;
		if (areaFactor < 1e-18) {
			return 0;
		}
		return 2.0 * integral / areaFactor;
	}

	/**
	 * Modified Newtonian Cp_max: the stagnation pressure behind a normal shock,
	 * normalised by the free-stream dynamic pressure q = (1.4/2) p M².
	 * <p>
	 * The shock itself is frozen (gamma = 1.4); the vibrationally excited gas
	 * behind it is then compressed to stagnation with the effective gamma at the
	 * post-shock static temperature, which follows from the ambient temperature.
	 * (Anderson, "Hypersonic and High-Temperature Gas Dynamics", Ch. 14.)
	 *
	 * @param mach               freestream Mach number
	 * @param ambientTemperature free-stream static temperature (K)
	 * @return Cp_max
	 */
	public static double calculateNewtonianCpMax(double mach, double ambientTemperature) {
		if (mach <= 1.0) {
			return calculateCpMax(mach, GAMMA) * AblationConfig.cpMaxScale;
		}
		double p2 = NormalShockRelations.pressureRatio(mach, GAMMA);
		double m2 = NormalShockRelations.downstreamMach(mach, GAMMA);
		double gammaPostShock = GAMMA;
		if (ambientTemperature > 0 && Double.isFinite(ambientTemperature)) {
			double t2 = ambientTemperature * NormalShockRelations.temperatureRatio(mach, GAMMA);
			gammaPostShock = AtmosphericConditions.effectiveGamma(t2);
		}
		double p02OverP2 = Math.pow(1.0 + (gammaPostShock - 1.0) / 2.0 * m2 * m2,
				gammaPostShock / (gammaPostShock - 1.0));
		double cpMax = (p2 * p02OverP2 - 1.0) / (0.5 * GAMMA * mach * mach);
		return cpMax * AblationConfig.cpMaxScale;
	}

	/**
	 * Compute the maximum (stagnation) pressure coefficient behind a normal
	 * shock using the Rayleigh pitot tube formula.
	 * <p>
	 * For M > 1, Cp_max is computed from the total pressure ratio across
	 * a normal shock combined with the isentropic stagnation relation.
	 * At very high Mach, Cp_max asymptotes to approximately 1.839 (for gamma=1.4).
	 *
	 * @param mach  freestream Mach number
	 * @param gamma ratio of specific heats
	 * @return maximum pressure coefficient Cp_max
	 */
	public static double calculateCpMax(double mach, double gamma) {
		if (mach <= 1.0) {
			// Subsonic: isentropic stagnation
			double term = 1.0 + (gamma - 1.0) / 2.0 * mach * mach;
			double p0_p = Math.pow(term, gamma / (gamma - 1.0));
			return 2.0 / (gamma * mach * mach) * (p0_p - 1.0);
		}

		double M2 = mach * mach;
		double gp1 = gamma + 1.0;
		double gm1 = gamma - 1.0;

		// Total pressure ratio across normal shock (Rayleigh pitot formula)
		double numerator = gp1 * gp1 * M2;
		double denominator = 4.0 * gamma * M2 - 2.0 * gm1;

		// Guard against edge cases
		if (denominator <= 0) {
			log.warn("Cp_max denominator non-positive at M={}, using simplified formula", mach);
			return 2.0 / (gamma * M2);
		}

		double pitotRatio = Math.pow(numerator / denominator, gamma / gm1)
				* (1.0 - gamma + 2.0 * gamma * M2) / gp1;

		return 2.0 / (gamma * M2) * (pitotRatio - 1.0);
	}

	/**
	 * Extend the existing empirical curve beyond its last point with the strip
	 * march, blended in over 0.5 Mach, and Modified Newtonian theory from M 4-6.
	 * Without this the curve would be constant-extrapolated past its last point.
	 */
	private void extendWithShockExpansion() {
		double[] xPoints = interpolator.getXPoints();
		if (xPoints == null || xPoints.length == 0) {
			return;
		}
		double maxExistingMach = xPoints[xPoints.length - 1];
		if (maxExistingMach >= MAX_SUPERSONIC_MACH - 0.1) {
			return;
		}

		double existingEndValue = interpolator.getValue(maxExistingMach);
		double blendEnd = Math.min(maxExistingMach + 0.5, MAX_SUPERSONIC_MACH);

		for (double m = maxExistingMach + 0.05; m <= MAX_SUPERSONIC_MACH + 0.001; m += 0.05) {
			double wn = newtonianBlendWeight(m);
			double analytical = 0;
			if (wn < 1) {
				analytical = calculateShockExpansionCd(m);
				if (!Double.isFinite(analytical)) {
					analytical = 0;
				}
				analytical = Math.max(0, analytical);
			}

			double w = 1;
			if (m <= blendEnd) {
				double t = (m - maxExistingMach) / (blendEnd - maxExistingMach);
				w = t * t * (3 - 2 * t);
			}
			interpolator.addPoint(m, (1 - w) * existingEndValue + w * (1 - wn) * analytical);
			newtonianWeight.addPoint(m, w * wn);
		}
	}

	/**
	 * Upstream OpenRocket's subsonic nose pressure drag: below the first point of
	 * the transonic curve, Cd = a*M^b + Cd(M=0) with Cd(M=0) = 0.8 sin²(phi),
	 * a and b chosen to match the value and slope of the first point, so the
	 * transonic rise continues the subsonic curve with a continuous slope.
	 */
	private void addSubsonicPowerLaw() {
		double min = interpolator.getXPoints()[0];
		double minValue = interpolator.getValue(min);
		if (minValue < 0.001) {
			// No interpolation necessary
			return;
		}

		double cdMach0 = 0.8 * pow2(sinphi);
		double minDeriv = (interpolator.getValue(min + 0.01) - minValue) / 0.01;

		// These should not occur, but might cause havoc for the interpolation
		if ((cdMach0 >= minValue - 0.01) || (minDeriv <= 0.01)) {
			return;
		}

		// Cd = a*M^b + cdMach0
		final double b = min * minDeriv / (minValue - cdMach0);
		final double a = (minValue - cdMach0) / Math.pow(min, b);

		for (double m = 0; m < min; m += 0.05) {
			interpolator.addPoint(m, a * Math.pow(m, b) + cdMach0);
		}
	}

	/**
	 * Taylor-Maccoll cone solutions tabulated once versus Mach number: the shock
	 * detachment half-angle and the sonic half-angle (above which the cone surface
	 * flow is subsonic), both by bisection; the surface Cp at detachment; and,
	 * at fixed fractions of the detachment angle, the surface Cp (stored as
	 * Cp / sin^2(delta)) and the surface Mach number.
	 */
	private static final class ConeTable {
		private static final int FRACTIONS = 16;
		private static final int BISECTIONS = 14;
		private static final double[] MACH;
		private static final double[] DETACHMENT_ANGLE;
		private static final double[] SONIC_ANGLE;
		private static final double[] DETACHMENT_CP;
		/** Total-pressure ratio across the cone shock at detachment. */
		private static final double[] DETACHMENT_P0;
		private static final double[][] CP_OVER_SIN2;
		private static final double[][] SURFACE_MACH;

		static {
			java.util.List<Double> machs = new java.util.ArrayList<>();
			for (double m = 1.05; m <= MAX_SUPERSONIC_MACH + 0.5; m += (m < 2 ? 0.05 : (m < 4 ? 0.1 : 0.25))) {
				machs.add(m);
			}
			int n = machs.size();
			MACH = new double[n];
			DETACHMENT_ANGLE = new double[n];
			SONIC_ANGLE = new double[n];
			DETACHMENT_CP = new double[n];
			DETACHMENT_P0 = new double[n];
			CP_OVER_SIN2 = new double[n][FRACTIONS + 1];
			SURFACE_MACH = new double[n][FRACTIONS + 1];

			double detLo = 0;
			double sonicLo = 0;
			for (int k = 0; k < n; k++) {
				double m = machs.get(k);
				// Both angles increase with Mach, so the previous values bracket from below
				double hi = Math.toRadians(70);
				for (int i = 0; i < BISECTIONS; i++) {
					double mid = 0.5 * (detLo + hi);
					if (solve(m, mid) != null) {
						detLo = mid;
					} else {
						hi = mid;
					}
				}
				hi = detLo;
				sonicLo = Math.min(sonicLo, detLo);
				for (int i = 0; i < BISECTIONS; i++) {
					double mid = 0.5 * (sonicLo + hi);
					ObliqueShockSolver.ObliqueShockResult res = solve(m, mid);
					if (res != null && res.m2 > 1.0) {
						sonicLo = mid;
					} else {
						hi = mid;
					}
				}
				MACH[k] = m;
				DETACHMENT_ANGLE[k] = detLo;
				SONIC_ANGLE[k] = sonicLo;
				ObliqueShockSolver.ObliqueShockResult det = solve(m, detLo);
				DETACHMENT_CP[k] = (det != null) ? surfaceCp(m, det) : calculateCpMax(m, GAMMA) * pow2(Math.sin(detLo));
				DETACHMENT_P0[k] = (det != null) ? det.totalPressureRatio : NormalShockRelations.totalPressureRatio(m, GAMMA);
				for (int j = 1; j <= FRACTIONS; j++) {
					double angle = detLo * j / FRACTIONS;
					ObliqueShockSolver.ObliqueShockResult res = solve(m, angle);
					if (res != null) {
						CP_OVER_SIN2[k][j] = surfaceCp(m, res) / pow2(Math.sin(angle));
						SURFACE_MACH[k][j] = res.m2;
					} else {
						CP_OVER_SIN2[k][j] = CP_OVER_SIN2[k][j - 1];
						SURFACE_MACH[k][j] = SURFACE_MACH[k][j - 1];
					}
				}
				CP_OVER_SIN2[k][0] = CP_OVER_SIN2[k][1];
				SURFACE_MACH[k][0] = m;
			}
		}

		private static ObliqueShockSolver.ObliqueShockResult solve(double mach, double angle) {
			try {
				return ObliqueShockSolver.solveCone(mach, angle, GAMMA);
			} catch (IllegalArgumentException e) {
				return null;
			}
		}

		private static double surfaceCp(double mach, ObliqueShockSolver.ObliqueShockResult res) {
			return 2.0 / (GAMMA * mach * mach) * (res.pressureRatio - 1.0);
		}

		/** Index k with MACH[k] &lt;= mach &lt; MACH[k+1], clamped to the table. */
		private static int index(double mach) {
			int k = java.util.Arrays.binarySearch(MACH, mach);
			if (k < 0) {
				k = -k - 2;
			}
			return Math.max(0, Math.min(MACH.length - 2, k));
		}

		private static double weight(int k, double mach) {
			return MathUtil.clamp((mach - MACH[k]) / (MACH[k + 1] - MACH[k]), 0, 1);
		}

		private static double lerp(double[] table, double mach) {
			int k = index(mach);
			double t = weight(k, mach);
			return (1 - t) * table[k] + t * table[k + 1];
		}

		static double detachmentAngle(double mach) {
			return lerp(DETACHMENT_ANGLE, mach);
		}

		static double sonicAngle(double mach) {
			return lerp(SONIC_ANGLE, mach);
		}

		static double detachmentCp(double mach) {
			return lerp(DETACHMENT_CP, mach);
		}

		static double detachmentTotalPressureRatio(double mach) {
			return lerp(DETACHMENT_P0, mach);
		}

		/** Surface Cp of a cone of the given half-angle (below detachment). */
		static double cp(double mach, double angle) {
			int k = index(mach);
			double t = weight(k, mach);
			double ratio = (1 - t) * fractionLerp(CP_OVER_SIN2[k], k, angle)
					+ t * fractionLerp(CP_OVER_SIN2[k + 1], k + 1, angle);
			return ratio * pow2(Math.sin(angle));
		}

		/** Surface Mach number of a cone of the given half-angle (below detachment). */
		static double surfaceMach(double mach, double angle) {
			int k = index(mach);
			double t = weight(k, mach);
			double m0 = fractionLerp(SURFACE_MACH[k], k, angle);
			double m1 = fractionLerp(SURFACE_MACH[k + 1], k + 1, angle);
			return (1 - t) * m0 + t * m1;
		}

		private static double fractionLerp(double[] row, int k, double angle) {
			double f = MathUtil.clamp(angle / DETACHMENT_ANGLE[k], 0, 1) * FRACTIONS;
			int j = Math.min(FRACTIONS - 1, (int) f);
			double u = f - j;
			return (1 - u) * row[j] + u * row[j + 1];
		}
	}

	// ---- Empirical transonic/supersonic data (NASA TR-R-100) ----

	private static final PolyInterpolator conicalPolyInterpolator = new PolyInterpolator(new double[] { 1.0, 1.3 },
			new double[] { 1.0, 1.3 });

	/**
	 * Build the empirical transonic interpolator for conical/ogive shapes.
	 * Uses a polynomial in M 1.0-1.3 and an analytical approximation above M 1.3.
	 * Retained for: (a) transonic baseline for analytical blending, and
	 * (b) reference curves used by POWER and PARABOLIC shapes.
	 */
	private static LinearInterpolator calculateTransonicInterpolator(double param, double sinphi) {
		LinearInterpolator interpolator = new LinearInterpolator();

		double cdMach1 = sinphi;
		double cdMach1_3 = 2.1 * pow2(sinphi) + 0.6019 * sinphi;

		double[] poly = conicalPolyInterpolator.interpolator(
				cdMach1, cdMach1_3,
				4 / (GAMMA + 1) * (1 - 0.5 * cdMach1), -1.1341 * sinphi);

		double mul = 0.72 * pow2(param - 0.5) + 0.82;

		for (double m = 1; m < 1.3001; m += 0.02) {
			interpolator.addPoint(m, mul * PolyInterpolator.eval(m, poly));
		}

		// Bridge the gap between the transonic polynomial (last point ~M1.30) and
		// the supersonic analytical formula (first point M1.32) by adding the
		// supersonic formula value at M1.32 explicitly.
		interpolator.addPoint(1.32, mul * (2.1 * pow2(sinphi) + 0.5 * sinphi / MathUtil.safeSqrt(1.32 * 1.32 - 1)));

		for (double m = 1.34; m < 4; m += 0.02) {
			interpolator.addPoint(m, mul * (2.1 * pow2(sinphi) + 0.5 * sinphi / MathUtil.safeSqrt(m * m - 1)));
		}

		return interpolator;
	}

}
