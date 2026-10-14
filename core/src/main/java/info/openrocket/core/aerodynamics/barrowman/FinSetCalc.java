package info.openrocket.core.aerodynamics.barrowman;

import static java.lang.Math.pow;
import static info.openrocket.core.util.MathUtil.pow2;

import java.util.Arrays;

import info.openrocket.core.aerodynamics.AblationConfig;
import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.AeroelasticModel;
import info.openrocket.core.aerodynamics.BarrowmanDragCalculator;
import info.openrocket.core.aerodynamics.shocks.ObliqueShockSolver;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.aerodynamics.PlumeModel;
import info.openrocket.core.aerodynamics.ShockGeometry;
import info.openrocket.core.aerodynamics.TwoDimensionalBaseDrag;
import info.openrocket.core.logging.Warning;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.SymmetricComponent;
import info.openrocket.core.util.BugException;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.CoordinateIF;
import info.openrocket.core.util.MathUtil;
import info.openrocket.core.util.Transformation;

public class FinSetCalc extends RocketComponentCalc {

	/** considers the stall angle as 20 degrees */
	private static final double STALL_ANGLE = (20 * Math.PI / 180);

	/** Mach number at which the SBLI chord reduction starts to fade in. */
	private static final double SBLI_MACH_MIN = 1.2;
	/** Mach number at which the SBLI chord reduction is fully applied. */
	private static final double SBLI_MACH_FULL = 1.4;
	/**
	 * Ratio of the imposed shock pressure rise to the free-interaction incipient-separation
	 * pressure rise over which separation is faded in (1 = incipient, this value = fully
	 * separated). Chapman, Kuehn &amp; Larson (NACA Report 1356) describe separation as
	 * developing progressively above the incipient pressure rise rather than switching on.
	 */
	private static final double SBLI_SEPARATION_FULL = 1.25;

	/**
	 * |M_local - M| scale of the local-flow weight. Small differences (minor shoulder
	 * expansions) are weighted down smoothly; differences beyond this are applied in full.
	 */
	private static final double LOCAL_MACH_WEIGHT_SCALE = 0.10;

	/** Number of divisions in the fin chords. */
	protected static final int DIVISIONS = 48;

	protected double macLength = Double.NaN; // MAC length
	protected double macLead = Double.NaN; // MAC leading edge position
	protected double macSpan = Double.NaN; // MAC spanwise position
	protected double finArea = Double.NaN; // Fin area
	protected double ar = Double.NaN; // Fin aspect ratio
	protected double span = Double.NaN; // Fin span
	protected double cosGamma = Double.NaN; // Cosine of midchord sweep angle
	protected double cosGammaLead = Double.NaN; // Cosine of leading edge sweep angle
	protected double rollSum = Double.NaN; // Roll damping sum term

	protected int interferenceFinCount = -1; // No. of fins in interference

	protected double[] chordLead = new double[DIVISIONS];
	protected double[] chordTrail = new double[DIVISIONS];
	protected double[] chordLength = new double[DIVISIONS];

	protected final WarningSet geometryWarnings = new WarningSet();

	private final double[] poly = new double[6];

	private final double thickness;
	/** Leading-edge bevel length (m), NaN when the geometry does not specify it. */
	private final double leadingEdgeBevelLength;
	private final double bodyRadius;
	private final int finCount;
	private final double cantAngle;
	private final FinSet.CrossSection crossSection;
	/** Trailing-edge thickness (m), NaN when the geometry does not specify it. */
	private final double trailingEdgeThickness;
	/**
	 * Trailing-edge wedge length x3 (m), NaN when the geometry does not specify it; 0 means no
	 * trailing wedge (a blunt-base or single-wedge section).
	 */
	private final double trailingEdgeBevelLength;
	/**
	 * Leading-edge radius (m), NaN when the geometry does not specify it. A stated radius, even
	 * zero, on an AIRFOIL section marks a sharp biconvex rather than a round-nosed airfoil.
	 */
	private final double leadingEdgeRadius;
	/** Nose diameter 2r / t implied for an AIRFOIL section without a stated radius; see {@link #airfoilNoseDiameterRatio}. */
	private final double airfoilNoseDiameterRatio;
	protected double rootChord = Double.NaN;

	/**
	 * Distance from nose tip to fin leading edge, for SBLI BL thickness estimate.
	 */
	private final double xFinFromNose;

	/** Aft end of the body chain from the component tree; see {@link #afterbodyLength()}. */
	private final double staticBodyAftX;
	/**
	 * Whether the fins sit on the main (on-axis) body, whose aft end the shock-geometry pass
	 * reports; fins on a pod or side booster use their own body chain instead.
	 */
	private final boolean onMainBody;

	/** Panel outline for the area-rule thickness wave drag; see {@link #planformStations}. */
	private final double[][] planformStations;
	/** Area-rule thickness wave drag of the panel, built on first supersonic use. */
	private volatile FinThicknessWaveDrag thicknessWaveDrag;

	// Aeroelastic coupling parameters (Phase 9a)
	private final double shearModulus; // Shear modulus of fin material (Pa)
	private final double torsionalJ; // Torsional second moment of area (m^4)

	/**
	 * builds a calculator of aerodynamic forces a specified fin
	 * 
	 * @param component The fin in consideration
	 */
	/// why is this accepting RocketComponent when it rejects?
	/// why not put FinSet in the parameter instead?
	public FinSetCalc(FinSet component) {
		super(component);

		this.thickness = component.getThickness();
		this.leadingEdgeBevelLength = component.getLeadingEdgeBevelLength();
		this.bodyRadius = component.getBodyRadius();
		this.finCount = component.getFinCount();

		this.cantAngle = component.getCantAngle();
		this.span = component.getSpan();
		this.finArea = component.getPlanformArea();
		this.crossSection = component.getCrossSection();
		this.trailingEdgeThickness = component.getTrailingEdgeThickness();
		this.trailingEdgeBevelLength = component.getTrailingEdgeBevelLength();
		this.leadingEdgeRadius = component.getLeadingEdgeRadius();

		// Distance from nose to fin leading edge (absolute x)
		double xFin = 0.0;
		try {
			CoordinateIF[] abs = component.toAbsolute(Coordinate.NUL);
			if (abs.length > 0) {
				xFin = abs[0].getX();
			}
		} catch (Exception e) {
			// If component is not yet attached, use 0
		}
		this.xFinFromNose = Math.max(xFin, 0.01); // floor to avoid degenerate cases
		this.staticBodyAftX = computeStaticBodyAftX(component);
		this.onMainBody = isOnMainBody(component);

		// Aeroelastic parameters from fin material
		String materialName = (component.getMaterial() != null) ? component.getMaterial().getName() : null;
		this.shearModulus = AeroelasticModel.getShearModulus(materialName);
		// Use root chord as representative chord for torsional J
		double rootChordInit = component.getLength();
		this.torsionalJ = AeroelasticModel.computeTorsionalJ(
				rootChordInit > 0 ? rootChordInit : 0.1, this.thickness);

		calculateFinGeometry(component);
		calculatePoly();
		calculateInterferenceFinCount(component);
		this.planformStations = planformStations(component.getFinPoints());
		this.airfoilNoseDiameterRatio = airfoilNoseDiameterRatio(chordLead, chordTrail, thickness);
	}

	/**
	 * Leading-edge radius of the NACA four-digit sections as a fraction of t^2 / c:
	 * r = 1.1019 (t/c)^2 c (Abbott and von Doenhoff, Theory of Wing Sections, Sec. 6.4 and
	 * Appendix I, e.g. "L.E. radius: 1.10" percent c for the NACA 0010).
	 */
	static final double NACA_FOUR_DIGIT_NOSE_RADIUS = 1.1019;

	/**
	 * Span-averaged nose diameter 2r / t of a round-nosed AIRFOIL section whose leading-edge radius is
	 * not stated, with the four-digit radius {@link #NACA_FOUR_DIGIT_NOSE_RADIUS} of the local chord
	 * (the plate thickness t is constant over the span, so t/c grows toward a tapered tip), at most a
	 * full round edge (2r = t). Trapezoidal rule over the chord strips of {@link #calculateFinGeometry}.
	 */
	static double airfoilNoseDiameterRatio(double[] lead, double[] trail, double thickness) {
		if (!(thickness > 0)) {
			return 0.0;
		}
		double sum = 0;
		double weights = 0;
		for (int i = 0; i < lead.length; i++) {
			double chord = trail[i] - lead[i];
			double ratio = chord > 0 ? Math.min(2 * NACA_FOUR_DIGIT_NOSE_RADIUS * thickness / chord, 1.0) : 1.0;
			double w = (i == 0 || i == lead.length - 1) ? 0.5 : 1.0;
			sum += w * ratio;
			weights += w;
		}
		return weights > 0 ? sum / weights : 0.0;
	}

	/** Most span stations of the planform given to the area-rule wave drag. */
	private static final int MAX_PLANFORM_STATIONS = 5;

	/**
	 * Span stations of the panel from its root, with the leading and trailing edges there
	 * ({y[], xLead[], xTrail[]}), at the outline's vertex levels (linear in between), or null
	 * for a degenerate outline. Outlines with more levels (curved fins) are sampled at
	 * {@link #MAX_PLANFORM_STATIONS} evenly spaced levels, their edges taken as chords between them.
	 */
	static double[][] planformStations(CoordinateIF[] finPoints) {
		if (finPoints == null || finPoints.length < 3) {
			return null;
		}
		// Span measured from the root chord line (first to last point), which on a tapering body
		// is not y = 0: the body surface is the reflection plane.
		CoordinateIF first = finPoints[0];
		CoordinateIF last = finPoints[finPoints.length - 1];
		double rootDx = last.getX() - first.getX();
		double rootSlope = Math.abs(rootDx) > MathUtil.EPSILON ? (last.getY() - first.getY()) / rootDx : 0.0;
		CoordinateIF[] points = new CoordinateIF[finPoints.length];
		for (int i = 0; i < finPoints.length; i++) {
			CoordinateIF p = finPoints[i];
			points[i] = p.setY(p.getY() - first.getY() - rootSlope * (p.getX() - first.getX()));
		}
		double yMin = Double.POSITIVE_INFINITY;
		double yMax = Double.NEGATIVE_INFINITY;
		double[] levels = new double[points.length];
		for (int i = 0; i < points.length; i++) {
			levels[i] = points[i].getY();
			yMin = Math.min(yMin, levels[i]);
			yMax = Math.max(yMax, levels[i]);
		}
		if (!(yMax - yMin > MathUtil.EPSILON)) {
			return null;
		}
		Arrays.sort(levels);
		int n = 0;
		for (double l : levels) {
			if (n == 0 || l - levels[n - 1] > 1e-9 * (yMax - yMin)) {
				levels[n++] = l;
			}
		}
		if (n > MAX_PLANFORM_STATIONS) {
			n = MAX_PLANFORM_STATIONS;
			for (int i = 0; i < n; i++) {
				levels[i] = yMin + (yMax - yMin) * i / (n - 1);
			}
		}
		double[] y = new double[n];
		double[] lead = new double[n];
		double[] trail = new double[n];
		for (int i = 0; i < n; i++) {
			double level = levels[i];
			double lo = Double.POSITIVE_INFINITY;
			double hi = Double.NEGATIVE_INFINITY;
			for (int j = 0; j < points.length; j++) {
				CoordinateIF p = points[j];
				CoordinateIF q = points[(j + 1) % points.length];
				double y1 = p.getY();
				double y2 = q.getY();
				if (level < Math.min(y1, y2) - 1e-12 || level > Math.max(y1, y2) + 1e-12) {
					continue;
				}
				if (Math.abs(y2 - y1) < 1e-12) {
					lo = Math.min(lo, Math.min(p.getX(), q.getX()));
					hi = Math.max(hi, Math.max(p.getX(), q.getX()));
				} else {
					double x = p.getX() + (q.getX() - p.getX()) * (level - y1) / (y2 - y1);
					lo = Math.min(lo, x);
					hi = Math.max(hi, x);
				}
			}
			if (!(hi >= lo)) {
				return null;
			}
			y[i] = level - yMin;
			lead[i] = lo;
			trail[i] = hi;
		}
		return new double[][] { y, lead, trail };
	}

	/*
	 * Calculates the non-axial forces produced by each set of fins.
	 * (normal and side forces, pitch, yaw and roll moments, CP position, CNa).
	 */
	@Override
	public void calculateNonaxialForces(FlightConditions conditions, Transformation transform,
			AerodynamicForces forces, WarningSet warnings) {

		warnings.addAll(geometryWarnings);
		pitchDampingPlanform = null;

		if (finArea < MathUtil.EPSILON || macSpan < MathUtil.EPSILON) {
			forces.setCm(0);
			forces.setCN(0);
			forces.setCP(Coordinate.ZERO);
			forces.setCroll(0);
			forces.setCrollDamp(0);
			forces.setCrollForce(0);
			forces.setCside(0);
			forces.setCyaw(0);
			return;
		}

		// Phase 3c: fin CNa is evaluated at the body-flow Mach number averaged over the panel
		// (planformStationMach). The body-surface dynamic-pressure ratio is not applied:
		// ShockGeometry gives the stream tube next to the body surface (behind a shoulder, the
		// entropy layer, where p is back to p_inf but M stays low), while most of the fin span
		// lies outside that layer. Applying it over the whole span moved the CP of fins behind
		// a flare forward by ~17 cm at M3 on MESOS.
		double mach = conditions.getMach();
		double localMach = mach;
		double stationMach = planformStationMach(mach);
		if (!Double.isNaN(stationMach)) {
			double deltaMach = transonicLocalMachCorrection(mach, stationMach);
			localMach = mach + localFlowWeight(deltaMach) * deltaMach;
		}

		//////// Calculate CNa. /////////

		// One fin without interference (both sub- and supersonic):
		double cna1 = calculateFinCNa1(conditions, localMach);

		// Apply SBLI on the same local-Mach basis used for fin CNa.
		double sbliChordRatio = computeSBLIChordReduction(conditions, localMach);
		cna1 *= sbliChordRatio;

		// Multiple fins with fin-fin interference
		double cna;
		double theta = conditions.getTheta();
		double angle = transform.getXrotation();

		// Compute basic CNa without interference effects
		cna = cna1 * MathUtil.pow2(Math.sin(theta - angle));

		// Take into account fin-fin interference effects
		switch (interferenceFinCount) {
			case 1:
			case 2:
			case 3:
			case 4:
				// No interference effect
				break;

			case 5:
				cna *= 0.948;
				break;

			case 6:
				cna *= 0.913;
				break;

			case 7:
				cna *= 0.854;
				break;

			case 8:
				cna *= 0.81;
				break;

			default:
				// Assume 75% efficiency
				cna *= 0.75;
				warnings.add(Warning.PARALLEL_FINS);
				break;
		}

		// Body-fin interference effect
		double r = bodyRadius;
		double tau = r / (span + r);
		if (Double.isNaN(tau) || Double.isInfinite(tau))
			tau = 0;
		double interferenceFactor = 1 + tau; // Classical Barrowman (subsonic)

		// Fin-body interference, NACA Report 1307: below M 0.8 Barrowman's 1 + tau, so subsonic
		// results are upstream OpenRocket's; above it the report's K_W(B) + K_B(W), with the
		// supersonic body carry-over acting at its own center of pressure.
		FinBodyInterference fbi = computeFinBodyInterference(localMach, tau, cna1,
				conditions.getRefArea());
		double xFinCP = macLead + calculateCPPos(localMach) * macLength;
		double totalFactor = fbi.finFactor + fbi.slenderCarryOver + fbi.supersonicCarryOver;
		double x = xFinCP;
		if (fbi.supersonicCarryOver > 0 && totalFactor > 0) {
			x = ((fbi.finFactor + fbi.slenderCarryOver) * xFinCP
					+ fbi.supersonicCarryOver * fbi.carryOverCP) / totalFactor;
		}
		cna *= totalFactor;

		// Phase 9a: Aeroelastic coupling — reduce CNa at high dynamic pressure
		// Use single-fin CNa (cna1) for aeroelastic analysis, not the total
		// multi-fin interferenced value (cna). The aeroelastic model analyzes
		// structural deflection of one fin under its own aerodynamic load.
		if (torsionalJ > 0) {
			double q = 0.5 * conditions.getAtmosphericConditions().getDensity()
					* MathUtil.pow2(conditions.getVelocity());
			if (q > AeroelasticModel.Q_THRESHOLD) {
				double cpArm = macSpan > 0 ? macSpan : span * 0.5;
				double etaAe = AeroelasticModel.computeEffectivenessClamped(
						q, finArea, cna1, cpArm, shearModulus, torsionalJ);
				if (AeroelasticModel.isDivergence(q, finArea, cna1, cpArm, shearModulus, torsionalJ)) {
					warnings.add(Warning.FIN_DIVERGENCE);
				}
				cna *= etaAe;
			}
		}

		// Phase 9e: Plume-induced flow separation — reduce fin effectiveness
		if (conditions.isPlumeActive() && span > 0) {
			double fOverlap = PlumeModel.computeFinOverlapFraction(
					conditions.getPlumeDiameter(), conditions.getPlumeBaseDiameter(), span);
			if (fOverlap > 0) {
				double etaPlume = PlumeModel.computeFinEffectiveness(fOverlap);
				cna *= etaPlume;
			}
		}

		// Calculate roll forces, reduce forcing above stall angle

		// Without body-fin interference effect:
		// forces.CrollForce = fins * (macSpan+r) * cna1 * component.getCantAngle() /
		// conditions.getRefLength();
		// With body-fin interference effect:
		forces.setCrollForce(
				(macSpan + r) * cna1 * interferenceFactor * cantAngle / conditions.getRefLength());

		if (conditions.getAOA() > STALL_ANGLE) {
			forces.setCrollForce(forces.getCrollForce() * MathUtil.clamp(
					1 - (conditions.getAOA() - STALL_ANGLE) / (STALL_ANGLE / 2), 0, 1));
		}
		forces.setCrollDamp(calculateDampingMoment(conditions));
		forces.setCroll(forces.getCrollForce() - forces.getCrollDamp());

		// Normal force at the effective incidence. In base-first flight (alpha near 180 deg)
		// the stream meets the fins edge-on again from behind, at an incidence of
		// pi - alpha, so the attached lift falls back to zero at alpha = 180 deg, exactly as
		// it does at alpha = 0 (the panel is symmetric; its normal force keeps the sign of
		// the crossflow, sin(alpha) &gt; 0, throughout). Holding the stall plateau
		// cna * 20 deg all the way to 180 deg left a finite fin normal force in purely axial
		// reversed flow, which the body crossflow (sin^2 alpha) cannot balance near 180 deg.
		forces.setCN(cna * MathUtil.min(conditions.getAOA(), Math.PI - conditions.getAOA(), STALL_ANGLE));
		forces.setCP(new Coordinate(x, 0, 0, cna));
		forces.setCm(forces.getCN() * x / conditions.getRefLength());
		setPitchDampingPlanform(mach);

		/*
		 * TODO: HIGH: Compute actual side force and yaw moment.
		 * This is not currently performed because it produces strange results for
		 * stable rockets that have two fins in the front part of the fuselage,
		 * where the rocket flies at an ever-increasing angle of attack. This may
		 * be due to incorrect computation of pitch/yaw damping moments.
		 */
		// if (fins == 1 || fins == 2) {
		// forces.Cside = fins * cna1 * Math.cos(theta-angle) * Math.sin(theta-angle);
		// forces.Cyaw = fins * forces.Cside * x / conditions.getRefLength();
		// } else {
		// forces.Cside = 0;
		// forces.Cyaw = 0;
		// }
		forces.setCside(0);
		forces.setCyaw(0);

	}

	/**
	 * Planform of the last {@link #calculateNonaxialForces} call for the linear-theory pitch
	 * damping ({@link SupersonicFinDamping}): { root leading edge (local x), root chord, beta,
	 * aspect ratio of the two panels, A tan(Lambda_LE), taper }, or null where it does not apply
	 * (subsonic freestream, switch off, degenerate planform).
	 */
	private double[] pitchDampingPlanform = null;

	/**
	 * Lowest Mach number at which the supersonic linear-theory damping is evaluated. Within the
	 * transonic band M 0.8 to this value the stability calculator blends from the subsonic
	 * heuristic, and the linear theory is held at its value here (the Mach-number freeze of
	 * transonic flow; Bryson, NACA TN 2560; NACA Report 1253 notes the local Mach numbers frozen
	 * near sonic). (M^2 - 1) / (t/c)^(2/3) = 1, the edge of the transonic regime in the correlation
	 * of NACA Report 1253, is M 1.1 for t/c = 0.10.
	 */
	public static final double DAMPING_LINEAR_THEORY_MACH = 1.1;

	private void setPitchDampingPlanform(double mach) {
		pitchDampingPlanform = null;
		if (!(mach > 0.8) || !info.openrocket.core.aerodynamics.AblationConfig.linearTheoryPitchDamping
				|| !(rootChord > MathUtil.EPSILON) || !(span > MathUtil.EPSILON) || !(ar > 0)) {
			return;
		}
		// Freestream Mach: the station-Mach correction, faded in over M 1-1.3, can move the fin's
		// local Mach several times faster than the freestream there, and the lift-lag terms vary
		// as 1 / beta^2 (campaign seed 24001931: Cmq 5 % per 0.002 of Mach at M 1.06)
		double m = Math.max(mach, DAMPING_LINEAR_THEORY_MACH);
		double tanLE = (chordLead[DIVISIONS - 1] - chordLead[0]) / span;
		double taper = (chordTrail[DIVISIONS - 1] - chordLead[DIVISIONS - 1]) / rootChord;
		pitchDampingPlanform = new double[] { chordLead[0], rootChord, Math.sqrt(m * m - 1), ar, ar * tanLE,
				taper };
	}

	/**
	 * The planform of the last {@link #calculateNonaxialForces} call for the supersonic
	 * linear-theory pitch damping, { root leading edge (local x), root chord, beta, A,
	 * A tan(Lambda_LE), taper }, or null where the strip-theory value stands alone.
	 */
	public double[] getPitchDampingPlanform() {
		return pitchDampingPlanform;
	}

	/** Mach band over which Barrowman's 1 + tau gives way to the NACA Report 1307 factors. */
	private static final double INTERFERENCE_BLEND_LOW = 0.8;
	private static final double INTERFERENCE_BLEND_HIGH = 1.2;
	/**
	 * Range of the Report 1307 applicability parameter (eq. 22) over which the slender-body
	 * K_B(W) gives way to the supersonic carry-over: the supersonic result is valid from 4,
	 * and the change is spread over one unit so the factor stays C1-continuous in Mach.
	 */
	private static final double CARRYOVER_APPLICABILITY_LOW = 4.0;
	private static final double CARRYOVER_APPLICABILITY_HIGH = 5.0;
	/** Mach number above which the supersonic carry-over is fully applied. */
	private static final double CARRYOVER_MACH_FULL = 1.3;

	/**
	 * Fin-body interference multipliers of the no-interference fin CNa, and the supersonic
	 * carry-over center of pressure in fin-local coordinates.
	 */
	static final class FinBodyInterference {
		/** Lift of the panels in the presence of the body, acting at the fin CP. */
		final double finFactor;
		/** Slender-body carry-over, taken at the fin CP. */
		final double slenderCarryOver;
		/** Supersonic carry-over, acting at {@link #carryOverCP}. */
		final double supersonicCarryOver;
		final double carryOverCP;

		FinBodyInterference(double finFactor, double slenderCarryOver, double supersonicCarryOver,
				double carryOverCP) {
			this.finFactor = finFactor;
			this.slenderCarryOver = slenderCarryOver;
			this.supersonicCarryOver = supersonicCarryOver;
			this.carryOverCP = carryOverCP;
		}
	}

	/**
	 * Fin-body interference after Pitts, Nielsen &amp; Kaattari, NACA Report 1307.
	 * <ul>
	 * <li>Below M 0.8: Barrowman's 1 + tau and no carry-over, exactly as upstream.</li>
	 * <li>Above M 1.2: the slender-body K_W(B) (eq. 18, which the report recommends at every
	 * speed) plus the body carry-over K_B(W). The carry-over is the slender-body value
	 * (eq. 21) where the applicability parameter of eq. 22 is below 4, and the supersonic
	 * planar-model carry-over (eqs. 23 and 25, {@link PittsNielsenKaattari#supersonicCarryOver})
	 * above 5, with a smoothstep between, faded in over M 1.0-1.3. The supersonic
	 * carry-over lands on the body inside the Mach lines from the root chord, is cut where
	 * the body ends, and acts at its own centroid.</li>
	 * <li>M 0.8-1.2: a smoothstep blend of the two, so CNa and CP are C1 in Mach.</li>
	 * </ul>
	 * The supersonic carry-over is an absolute lift, so it is expressed relative to this
	 * fin's own single-panel CNa.
	 *
	 * @param mach    Mach number at the fin
	 * @param tau     body radius over body radius plus fin span
	 * @param cna1    single-panel CNa (per reference area)
	 * @param refArea reference area
	 */
	FinBodyInterference computeFinBodyInterference(double mach, double tau, double cna1,
			double refArea) {
		double barrowman = 1 + tau;
		double wMach = smoothstep((mach - INTERFERENCE_BLEND_LOW)
				/ (INTERFERENCE_BLEND_HIGH - INTERFERENCE_BLEND_LOW));
		if (wMach <= 0 || tau <= 0) {
			return new FinBodyInterference(barrowman, 0, 0, 0);
		}
		double kWB = PittsNielsenKaattari.kWBSlenderBody(tau);
		double kBWSlender = PittsNielsenKaattari.kBWSlenderBody(tau);

		double wSupersonic = 0;
		double kBWSupersonic = 0;
		double carryOverCP = 0;
		if (mach > 1 && rootChord > MathUtil.EPSILON && span > MathUtil.EPSILON && cna1 > 0) {
			double beta = Math.sqrt(mach * mach - 1);
			double tanLE = Math.max(chordLead[DIVISIONS - 1] - chordLead[0], 0) / span;
			double taper = (chordTrail[DIVISIONS - 1] - chordLead[DIVISIONS - 1]) / rootChord;
			double applicability = PittsNielsenKaattari.supersonicApplicability(beta, ar,
					MathUtil.clamp(taper, 0, 1), tanLE);
			// Transonically the report (and DATCOM 4.3.1.2-B) uses slender-body theory, so the
			// supersonic carry-over is also faded in over M 1.0-1.3
			wSupersonic = smoothstep((applicability - CARRYOVER_APPLICABILITY_LOW)
					/ (CARRYOVER_APPLICABILITY_HIGH - CARRYOVER_APPLICABILITY_LOW))
					* smoothstep((mach - 1) / (CARRYOVER_MACH_FULL - 1));
			if (wSupersonic > 0) {
				double[] carry = PittsNielsenKaattari.supersonicCarryOver(beta, tanLE,
						2 * bodyRadius, rootChord, afterbodyLength());
				// Carry-over lift of one panel per unit (q alpha A_ref), relative to the panel CNa
				kBWSupersonic = carry[0] / refArea / cna1;
				carryOverCP = chordLead[0] + carry[1];
			}
		}
		double fin = (1 - wMach) * barrowman + wMach * kWB;
		double slender = wMach * (1 - wSupersonic) * kBWSlender;
		double supersonic = wMach * wSupersonic * kBWSupersonic;
		return new FinBodyInterference(fin, slender, supersonic, carryOverCP);
	}

	/**
	 * Length of body behind the fin root trailing edge, from the active body's aft end in the
	 * shock-geometry pass, else from the component tree; infinite (a long afterbody) when
	 * neither is available. Negative where the root chord overhangs the body end, so that the
	 * carry-over is cut along the root chord too.
	 */
	private double afterbodyLength() {
		double bodyAft = shockGeometry != null && onMainBody ? shockGeometry.getBodyAftX() : Double.NaN;
		if (Double.isNaN(bodyAft)) {
			bodyAft = staticBodyAftX;
		}
		if (Double.isNaN(bodyAft)) {
			return Double.POSITIVE_INFINITY;
		}
		return bodyAft - (componentAbsoluteX + chordTrail[0]);
	}

	/**
	 * Whether the body the fin set is mounted on lies on the rocket axis, as the main body of
	 * the shock-geometry pass does (an on-axis pod set counts as main body).
	 */
	private static boolean isOnMainBody(FinSet component) {
		RocketComponent parent = component.getParent();
		if (parent == null) {
			return true;
		}
		try {
			for (CoordinateIF c : parent.toAbsolute(Coordinate.NUL)) {
				if (Math.hypot(c.getY(), c.getZ()) <= 1e-6) {
					return true;
				}
			}
			return false;
		} catch (Exception e) {
			return true;
		}
	}

	/**
	 * Aft end of the body chain the fin set is mounted on, from the component tree (all
	 * stages), used when no shock-geometry pass provides the active body's aft end and for
	 * fins on a pod or side booster.
	 */
	private static double computeStaticBodyAftX(FinSet component) {
		if (!(component.getParent() instanceof SymmetricComponent)) {
			return Double.NaN;
		}
		double aft = Double.NaN;
		SymmetricComponent s = (SymmetricComponent) component.getParent();
		for (int i = 0; s != null && i < 256; i++) {
			try {
				CoordinateIF[] abs = s.toAbsolute(Coordinate.NUL);
				if (abs.length > 0) {
					double end = abs[0].getX() + s.getLength();
					aft = Double.isNaN(aft) ? end : Math.max(aft, end);
				}
			} catch (Exception e) {
				return aft;
			}
			s = s.getNextSymmetricComponent();
		}
		return aft;
	}

	/**
	 * Returns the MAC length of the fin. This is required in the friction drag
	 * computation.
	 * 
	 * @return the MAC length of the fin.
	 */
	public double getMACLength() {
		return macLength;
	}

	public double getMidchordPos() {
		return macLead + 0.5 * macLength;
	}

	/**
	 * Freestream Mach number from which the local-Mach correction at the fin station has its
	 * full shock-expansion value; see {@link #transonicLocalMachCorrection}.
	 */
	static final double LOCAL_MACH_TRANSONIC_FULL = 1.3;

	/**
	 * Local-minus-freestream Mach number at the fin station, faded in over the transonic band
	 * M 1 to {@link #LOCAL_MACH_TRANSONIC_FULL} by a smoothstep.
	 * <p>
	 * {@link ShockGeometry} marches the surface flow by shock-expansion theory, which needs a
	 * supersonic stream behind the nose shock. Just above M 1 the bow shock stands detached and
	 * the march starts from sonic flow at the first convex turn, so the unblended station Mach
	 * number behind a nose or a reducer is already that of a fully expanded supersonic stream
	 * (up to 3.7 at M 1.001 on the fuzz campaign rockets) and changes little with freestream
	 * Mach. ShockGeometry fades it in linearly over M 1.0-1.1, so the Mach number at the fins
	 * rose by up to 25 per unit freestream Mach and the fin CNa changed by 3-12 % per 0.002 of
	 * Mach (fuzz round 4, seeds 5024119, 9001031 and others), well inside the transonic band.
	 * <p>
	 * Measured transonic flows do the opposite: the local Mach number on a body surface is
	 * stationary at M 1 and stays nearly constant somewhat below and above it, the "Mach number
	 * freeze" (Bryson, NACA TN 2560 / Report 1094, interferometry on wedge and circular-arc
	 * sections). The station correction is therefore applied with
	 * zero slope at M 1 and reaches its full value only where the fin model also completes its
	 * other transonic-to-supersonic changes ({@code CARRYOVER_MACH_FULL} and
	 * {@code TS_MACH_FULL}, M 1.3; the slender-body methods of NACA Report 1307 and DATCOM
	 * 4.3.1.2 are used below it). The near-sonic blend of ShockGeometry is divided out first,
	 * so that from M 1.3 on the correction is exactly the one used before and below M 1 the
	 * fin keeps freestream Mach.
	 *
	 * @param mach          freestream Mach number
	 * @param stationMach   local Mach number of the fin station from ShockGeometry
	 * @return local minus freestream Mach number to apply at the fin
	 */
	static double transonicLocalMachCorrection(double mach, double stationMach) {
		if (mach >= LOCAL_MACH_TRANSONIC_FULL) {
			return stationMach - mach;
		}
		double blend = ShockGeometry.nearSonicBlend(mach);
		if (blend <= 0) {
			return 0;
		}
		double unblended = (stationMach - mach) / blend;
		return smoothstep((mach - 1.0) / (LOCAL_MACH_TRANSONIC_FULL - 1.0)) * unblended;
	}

	/**
	 * Weight given to the local-flow correction at the fin station, as a function of the
	 * local-minus-freestream Mach difference.
	 * <p>
	 * Small differences, such as the expansion fan at a 1-2 deg shoulder (|dM| ~ 0.08),
	 * barely change fin CNa and are weighted down; large ones, such as the Mach drop behind
	 * a strong body shock, are applied in full. The weight is a smoothstep in |dM|, so the
	 * effective local Mach varies continuously with flight condition.
	 *
	 * @param deltaMach local Mach minus freestream Mach
	 * @return weight in [0, 1]
	 */
	private static double localFlowWeight(double deltaMach) {
		return smoothstep(Math.abs(deltaMach) / LOCAL_MACH_WEIGHT_SCALE);
	}

	/** Span bands of the planform average in {@link #planformStationMach}. */
	private static final int STATION_SPAN_BANDS = 12;

	/**
	 * Body-flow Mach number seen by the fin panel: the ShockGeometry surface Mach number carried
	 * out over the planform along the Mach lines and averaged over the panel area, or NaN where
	 * there is no supersonic body flow (subsonic, or no shock-geometry pass).
	 * <p>
	 * ShockGeometry gives the state of the stream tube along the body surface. A disturbance
	 * that the body makes at station xi (the expansion at a nose shoulder or boattail, the
	 * compression at a flare, and its pressure recovery behind) reaches the point at height y
	 * above the fin root along the Mach line, at x = xi + beta y, and in an axisymmetric field
	 * its strength falls as the inverse square root of the distance from the axis. That is the
	 * first-order rule of axisymmetric supersonic flow: Whitham, "The flow pattern of a supersonic
	 * projectile", Comm. Pure Appl. Math. 5 (1952) 301-348, whose pressure perturbation is
	 * gamma M^2 F(x - beta r) / sqrt(2 beta r); the same r^(-1/2) decay of weak waves follows
	 * from the axisymmetric term of the compatibility relations along the characteristics (Ames
	 * Research Staff, NACA Report 1135, 1953, the axially symmetric method of characteristics).
	 * The perturbation of the surface Mach number at the fin point (x, y) is
	 * therefore taken as that of the surface station at x - beta y, scaled by
	 * sqrt(r_b / (r_b + y)), and it is zero where that station lies ahead of the nose tip.
	 * The panel then sees the area average of these values over the midlines of
	 * {@link #STATION_SPAN_BANDS} span bands, weighted by the local chord. An area weighting is
	 * the load distribution of the Ackeret panel, whose lift per unit area is uniform.
	 * <p>
	 * Along each chord the average is the exact integral of the piecewise-linear station
	 * values ({@link ShockGeometry#surfaceMachPerturbationIntegral}). The surface Mach number
	 * jumps where the march puts a shock or a corner expansion at one station, and it jumps
	 * from freestream at the nose tip, so the area of the panel behind such a wave changes
	 * continuously with Mach number while the wave sweeps across it. Point samples (4 per chord
	 * before) instead stepped each time one crossed the wave: the panel Mach number stepped by
	 * six to seven times its smooth change per 0.002 of Mach, and the fin CNa and pitch damping of
	 * rockets with fins near the centre of gravity by 3-9 % (fuzz round 6, seeds 18024957,
	 * 18044400 and others).
	 * <p>
	 * Before, the station value at the root leading edge was applied over the whole panel. The
	 * expanded layer behind a nose shoulder or a reducer is thin compared with the span of most
	 * fins, and the root-leading-edge value made the fins of short rockets behind such a corner
	 * fly at up to 1.5 times freestream Mach over the whole span. At the root the rule returns
	 * the station value, so a fin of vanishing span sees exactly the surface flow.
	 *
	 * @param mach freestream Mach number
	 * @return area-averaged body-flow Mach number at the panel, or NaN
	 */
	double planformStationMach(double mach) {
		if (shockGeometry == null || !shockGeometry.isSupersonic()) {
			return Double.NaN;
		}
		if (!info.openrocket.core.aerodynamics.AblationConfig.planformStationMach
				|| !onMainBody || !(bodyRadius > 0) || !(span > 0)) {
			// Off the main body the stations do not describe the flow at the panel; keep the
			// station at the fin position, as before.
			ShockGeometry.LocalConditions local = getLocalConditions(shockGeometry);
			return local != null ? local.localMach : Double.NaN;
		}
		double beta = MathUtil.safeSqrt(mach * mach - 1);
		double sum = 0;
		double weight = 0;
		int perBand = DIVISIONS / STATION_SPAN_BANDS;
		for (int band = 0; band < STATION_SPAN_BANDS; band++) {
			int i = band * perBand + perBand / 2;
			double chord = chordTrail[i] - chordLead[i];
			if (!(chord > 0)) {
				continue;
			}
			double y = i * span / (DIVISIONS - 1);
			double decay = Math.sqrt(bodyRadius / (bodyRadius + y));
			double xLead = componentAbsoluteX + chordLead[i] - beta * y;
			sum += decay * shockGeometry.surfaceMachPerturbationIntegral(xLead, xLead + chord, mach);
			weight += chord;
		}
		if (!(weight > 0)) {
			ShockGeometry.LocalConditions local = getLocalConditions(shockGeometry);
			return local != null ? local.localMach : Double.NaN;
		}
		return mach + sum / weight;
	}

	/**
	 * Pre-calculates the fin geometry values.
	 */
	protected void calculateFinGeometry(FinSet component) {

		span = component.getSpan();
		finArea = component.getPlanformArea();
		if (finArea < MathUtil.EPSILON) {
			geometryWarnings.add(Warning.ZERO_AREA_FIN, component);
			ar = 0;
		} else {
			ar = 2 * pow2(span) / finArea;
		}

		// Check geometry; don't consider points along fin root for this
		// (doing so will cause spurious jagged fin warnings)
		CoordinateIF[] points = component.getFinPoints();
		geometryWarnings.clear();
		boolean down = false;
		for (int i = 1; i < points.length; i++) {
			if ((points[i].getY() > points[i - 1].getY() + 0.001) && down) {
				geometryWarnings.add(Warning.JAGGED_EDGED_FIN, component);
				break;
			}
			if (points[i].getY() < points[i - 1].getY() - 0.001) {
				down = true;
			}
		}

		if ((bodyRadius > 0) && (thickness > bodyRadius / 2)) {
			// Add warnings (radius/2 == diameter/4)
			geometryWarnings.add(Warning.THICK_FIN, component);
		}

		// Calculate the chord lead and trail positions and length. We do need the
		// points
		// along the root for this
		points = component.getFinPointsWithRoot();
		Arrays.fill(chordLead, Double.POSITIVE_INFINITY);
		Arrays.fill(chordTrail, Double.NEGATIVE_INFINITY);
		Arrays.fill(chordLength, 0);

		for (int point = 1; point < points.length; point++) {
			double x1 = points[point - 1].getX();
			double y1 = points[point - 1].getY();
			double x2 = points[point].getX();
			double y2 = points[point].getY();

			// Don't use the default EPSILON since it is too small
			// and causes too much numerical instability in the computation of x below
			if (MathUtil.equals(y1, y2, 0.001))
				continue;

			int i1 = (int) (y1 * 1.0001 / span * (DIVISIONS - 1));
			int i2 = (int) (y2 * 1.0001 / span * (DIVISIONS - 1));
			i1 = MathUtil.clamp(i1, 0, DIVISIONS - 1);
			i2 = MathUtil.clamp(i2, 0, DIVISIONS - 1);
			if (i1 > i2) {
				int tmp = i2;
				i2 = i1;
				i1 = tmp;
			}

			for (int i = i1; i <= i2; i++) {
				// Intersection point (x,y)
				// Note that y can be outside the bounds of the line
				// defined by (x1, y1) (x2 y2) so x can similarly be outside
				// the bounds. If the line is nearly horizontal, it can be
				// 'way outside. We want to get the whole "strip", so we
				// don't clamp y; however, we do clamp x to avoid numerical
				// instabilities
				double y = i * span / (DIVISIONS - 1);
				double x = MathUtil.clamp((y - y2) / (y1 - y2) * x1 + (y1 - y) / (y1 - y2) * x2,
						Math.min(x1, x2), Math.max(x1, x2));
				if (x < chordLead[i])
					chordLead[i] = x;
				if (x > chordTrail[i])
					chordTrail[i] = x;

				// TODO: LOW: If fin point exactly on chord line, might be counted twice:
				if (y1 < y2) {
					chordLength[i] -= x;
				} else {
					chordLength[i] += x;
				}
			}
		}

		// Check and correct any inconsistencies
		for (int i = 0; i < DIVISIONS; i++) {
			if (Double.isInfinite(chordLead[i]) || Double.isInfinite(chordTrail[i]) ||
					Double.isNaN(chordLead[i]) || Double.isNaN(chordTrail[i])) {
				chordLead[i] = 0;
				chordTrail[i] = 0;
			}
			if (chordLength[i] < 0 || Double.isNaN(chordLength[i])) {
				chordLength[i] = 0;
			}
			if (chordLength[i] > chordTrail[i] - chordLead[i]) {
				chordLength[i] = chordTrail[i] - chordLead[i];
			}
		}

		// Root chord from the chord arrays at span station 0
		rootChord = chordTrail[0] - chordLead[0];
		if (rootChord < 0 || Double.isNaN(rootChord)) {
			rootChord = 0;
		}

		/*
		 * Calculate fin properties:
		 * 
		 * macLength // MAC length
		 * macLead // MAC leading edge position
		 * macSpan // MAC spanwise position
		 * ar // Fin aspect ratio (already set)
		 * span // Fin span (already set)
		 */
		macLength = 0;
		macLead = 0;
		macSpan = 0;
		cosGamma = 0;
		cosGammaLead = 0;
		rollSum = 0;
		double area = 0;
		double radius = component.getFinFront().getY();

		final double dy = span / (DIVISIONS - 1);
		for (int i = 0; i < DIVISIONS; i++) {
			double length = chordTrail[i] - chordLead[i];
			double y = i * dy;

			macLength += length * length;
			macSpan += y * length;
			macLead += chordLead[i] * length;
			area += length;
			rollSum += chordLength[i] * pow2(radius + y);

			if (i > 0) {
				double dx = (chordTrail[i] + chordLead[i]) / 2 - (chordTrail[i - 1] + chordLead[i - 1]) / 2;
				double hypot = MathUtil.hypot(dx, dy);
				if (hypot != 0) {
					cosGamma += dy / hypot;
				}

				dx = chordLead[i] - chordLead[i - 1];
				hypot = MathUtil.hypot(dx, dy);
				if (hypot != 0) {
					cosGammaLead += dy / hypot;
				}
			}
		}

		macLength *= dy;
		// logger.debug("macLength = {}", macLength);
		macSpan *= dy;
		macLead *= dy;
		area *= dy;
		rollSum *= dy;
		if (area > MathUtil.EPSILON) {
			macLength /= area;
			macSpan /= area;
			macLead /= area;
		} else {
			macLength = 0;
			macSpan = 0;
			macLead = 0;
		}
		cosGamma /= (DIVISIONS - 1);
		cosGammaLead /= (DIVISIONS - 1);
	}

	/////////////// CNa1 calculation ////////////////

	private static final double CNA_SUBSONIC = 0.9;
	private static final double CNA_SUPERSONIC = 1.5;

	/**
	 * Transonic similarity parameter K = (M^2 - 1) / (t/c)^(2/3) at which the transonic bridge
	 * reaches the finite-panel linear theory (switch {@code AblationConfig.transonicFinLiftAnchor}).
	 * In the transonic-similarity correlation of 22 rectangular wings of NACA Report 1253 (McDevitt;
	 * Fig. 4, (t/c)^(1/3) dC_L/d alpha against K for A (t/c)^(1/3) = 0.25-2.5) the measured slopes
	 * end at K = 1 and the transonic hump of the larger A (t/c)^(1/3) is over by K = 1-2; at K = 2
	 * finite-panel linear theory lies within a few percent of the A (t/c)^(1/3) &lt;= 1 curves
	 * ({@code TransonicFinLiftReport1253Test}).
	 */
	static final double LINEAR_LIFT_SIMILARITY_K = 2.0;
	/**
	 * Thinnest section of the Report 1253 correlation (t/c = 0.02); thinner fins take its anchor
	 * (M 1.07), so the bridge never ends where beta A is near zero and the linear-theory slope in
	 * Mach is unbounded.
	 */
	static final double LINEAR_LIFT_MIN_THICKNESS_RATIO = 0.02;

	/**
	 * Upper end of the transonic CNa bridge: M 1.5 as in Barrowman, or with
	 * {@code AblationConfig.transonicFinLiftAnchor} the Mach number where the transonic similarity
	 * parameter of the fin section reaches {@link #LINEAR_LIFT_SIMILARITY_K}, at most M 1.5.
	 */
	private double supersonicAnchorMach() {
		if (!info.openrocket.core.aerodynamics.AblationConfig.transonicFinLiftAnchor
				|| !info.openrocket.core.aerodynamics.AblationConfig.finitePanelSupersonicLift
				|| !(macLength > MathUtil.EPSILON)) {
			return CNA_SUPERSONIC;
		}
		double tau = Math.max(thickness / macLength, LINEAR_LIFT_MIN_THICKNESS_RATIO);
		return Math.min(CNA_SUPERSONIC, Math.sqrt(1 + LINEAR_LIFT_SIMILARITY_K * Math.cbrt(tau * tau)));
	}

	/**
	 * Weight of a Busemann higher-order term in a flow deflection delta: 1 while delta is at most
	 * half the shock-detachment deflection delta_max(M) of NACA Report 1135, falling (smoothstep)
	 * to 0 at delta_max. The Busemann coefficients are the Taylor coefficients of the oblique-shock
	 * pressure in the deflection, and the shock polar has a square-root branch point at
	 * delta_max, so the series converges only for delta &lt; delta_max and its truncation error
	 * grows like (delta / delta_max)^n; beyond delta_max the leading edge has no attached shock.
	 * Near M 1, where delta_max goes to zero and K2 and K3 grow as beta^-4 and beta^-7, this keeps
	 * the second-order thickness lift and the cubic term bounded (with the switch
	 * {@code AblationConfig.transonicFinLiftAnchor}; otherwise 1).
	 */
	/**
	 * Weight of the second-order thickness lift of a section whose faces are inclined by theta to
	 * the chord (switch {@code AblationConfig.transonicFinLiftAnchor}; otherwise 1). Busemann's
	 * expansion needs the attached leading-edge shock, so the term is 0 up to the
	 * shock-detachment Mach number of a wedge of half-angle theta (NACA Report 1135; M 1.12 for
	 * the Basic Finner's 2.3 deg faces) and is faded in (smoothstep) to full at M 1.5, the end of
	 * Barrowman's transonic band, where it used to enter through the bridge's end value. Within the
	 * band it is also limited by {@link #busemannSeriesWeight}.
	 */
	static double thicknessLiftWeight(double mach, double theta, double machDetach) {
		if (!info.openrocket.core.aerodynamics.AblationConfig.transonicFinLiftAnchor || !(theta > 0)) {
			return 1;
		}
		double machFull = Math.max(CNA_SUPERSONIC, machDetach + 0.1);
		return smoothstep((mach - machDetach) / (machFull - machDetach)) * busemannSeriesWeight(mach, theta);
	}

	/** Detachment Mach number of this fin's face angle (cached: the geometry is fixed). */
	private double detachmentMachTheta = Double.NaN;
	private double detachmentMach = Double.NaN;

	private double thicknessDetachmentMach(double theta) {
		if (theta != detachmentMachTheta) {
			detachmentMach = wedgeDetachmentMach(theta);
			detachmentMachTheta = theta;
		}
		return detachmentMach;
	}

	/** Lowest Mach number at which a wedge of half-angle theta has an attached shock. */
	static double wedgeDetachmentMach(double theta) {
		double lo = 1.0;
		double hi = 10.0;
		if (info.openrocket.core.aerodynamics.shocks.ObliqueShockSolver.maxDeflectionAngle(hi) <= theta) {
			return hi;
		}
		for (int i = 0; i < 60; i++) {
			double mid = 0.5 * (lo + hi);
			if (info.openrocket.core.aerodynamics.shocks.ObliqueShockSolver.maxDeflectionAngle(mid) > theta) {
				hi = mid;
			} else {
				lo = mid;
			}
		}
		return hi;
	}

	static double busemannSeriesWeight(double mach, double delta) {
		if (!info.openrocket.core.aerodynamics.AblationConfig.transonicFinLiftAnchor || !(delta > 0)) {
			return 1;
		}
		if (!(mach > 1)) {
			return 0;
		}
		double ratio = delta / info.openrocket.core.aerodynamics.shocks.ObliqueShockSolver.maxDeflectionAngle(mach);
		return 1 - smoothstep(2 * ratio - 1);
	}

	/** Lower Mach boundary of transonic wave drag blend region. */
	private static final double WAVE_DRAG_LOW = 0.9;
	/** Upper Mach boundary of transonic wave drag blend region. */
	private static final double WAVE_DRAG_HIGH = 1.2;

	/**
	 * Freestream Mach range over which the transonic-similarity override fades in. Below
	 * the start the fin CNa is exactly the Barrowman value, so thick fins (whose K_trans
	 * reaches the similarity regime from about M 0.75) keep their subsonic results.
	 */
	private static final double TS_MACH_START = 0.9;
	private static final double TS_MACH_FULL = 1.3;
	/** Thickness ratio below which the transonic-similarity override is off. */
	private static final double TS_THICKNESS_START = 0.005;
	/** Thickness ratio above which the transonic-similarity override has full weight. */
	private static final double TS_THICKNESS_FULL = 0.015;

	/**
	 * Half-width, in m = beta cot(Lambda_LE), of the C1 bridge between subsonic- and
	 * supersonic-leading-edge lift theory. Linear theory has a slope discontinuity at the
	 * sonic leading edge (m = 1); the bridge only removes the kink.
	 */
	private static final double SONIC_LE_BLEND = 0.1;
	private static final double SONIC_LE_LOW = 1.0 - SONIC_LE_BLEND;
	private static final double SONIC_LE_HIGH = 1.0 + SONIC_LE_BLEND;
	private static final double SONIC_LE_RATIO_LOW = subsonicLeadingEdgeLiftRatio(SONIC_LE_LOW);
	private static final double SONIC_LE_SLOPE_LOW =
			(subsonicLeadingEdgeLiftRatio(SONIC_LE_LOW + 1e-6)
					- subsonicLeadingEdgeLiftRatio(SONIC_LE_LOW - 1e-6)) / 2e-6;

	private static final double GAMMA = 1.4;

	/*
	 * Busemann supersonic airfoil coefficients, Cp = K1 eta + K2 eta^2 + K3 eta^3 (Busemann
	 * 1935; as used by Barrowman 1967), in closed form for any supersonic Mach.
	 *
	 * K2 is Busemann's second-order coefficient ((gamma + 1) M^4 - 4 beta^2) / (2 beta^4), the
	 * second derivative of the exact oblique-shock and Prandtl-Meyer pressures at zero
	 * deflection (Liepmann & Roshko 1957; checked against the exact relations of NACA Report
	 * 1135 in BusemannThicknessLiftTest). Barrowman's thesis lists it with 4 beta^4, half that
	 * value; in his panel normal force the K2 terms cancel, and here K2 enters only the
	 * second-order thickness lift of supersonicCNa1.
	 *
	 * K3 is the mean of the third-order coefficients of the two faces of a plate at incidence,
	 * K3 = (C3,shock + C3,isentropic) / 2, so that the cubic term of the panel normal force,
	 * Cp(alpha) - Cp(-alpha), is 2 K3 alpha^3. The isentropic (Prandtl-Meyer) face has
	 * Busemann's third-order coefficient
	 * <pre>
	 * C3 = ((g + 1) M^8 + (2 g^2 - 7 g - 5) M^6 + 10 (g + 1) M^4 - 12 M^2 + 8) / (6 beta^7)
	 * </pre>
	 * and the compression face, turned through the oblique shock, has C3 - D with the
	 * third-order entropy term of the shock
	 * <pre>
	 * D = (g + 1) M^4 ((5 - 3 g) M^4 + (4 g - 12) M^2 + 8) / (48 beta^7).
	 * </pre>
	 * Both are the third-order Taylor coefficients of the exact oblique-shock and Prandtl-Meyer
	 * pressures of NACA Report 1135, checked against those relations in
	 * BusemannThicknessLiftTest. Barrowman's K3 was C3 without the -12 M^2 term and without D;
	 * twice it exceeded the exact cubic coefficient C3 - D + C3 by 60 % at M 1.5, 13 % at M 2 and
	 * 3 % at M 3. K3 acts only through alpha^2 in the fin normal force and through the cube of the
	 * local inflow angle in the supersonic roll damping.
	 */
	static double busemannK1(double mach) {
		return 2.0 / MathUtil.safeSqrt(mach * mach - 1);
	}

	static double busemannK2(double mach) {
		double beta2 = mach * mach - 1;
		return ((GAMMA + 1) * pow(mach, 4) - 4 * beta2) / (2 * pow2(beta2));
	}

	static double busemannK3(double mach) {
		double m2 = mach * mach;
		double m4 = m2 * m2;
		double beta7 = pow(MathUtil.safeSqrt(m2 - 1), 7);
		double isentropic = ((GAMMA + 1) * m4 * m4 + (2 * pow2(GAMMA) - 7 * GAMMA - 5) * m4 * m2
				+ 10 * (GAMMA + 1) * m4 - 12 * m2 + 8) / (6 * beta7);
		double shockEntropy = (GAMMA + 1) * m4 * ((5 - 3 * GAMMA) * m4 + (4 * GAMMA - 12) * m2 + 8)
				/ (48 * beta7);
		return isentropic - shockEntropy / 2;
	}

	/**
	 * Complete elliptic integral of the second kind E(k), by the arithmetic-geometric mean
	 * (Abramowitz &amp; Stegun 17.6).
	 */
	static double ellipticE(double k) {
		if (k >= 1.0) {
			return 1.0; // limit; the AGM below needs k < 1
		}
		double a = 1.0;
		double b = Math.sqrt(Math.max(1.0 - k * k, 0.0));
		double sum = 0.5 * k * k;
		double weight = 0.5;
		for (int i = 0; i < 40 && Math.abs(a - b) > 1e-15; i++) {
			double c = 0.5 * (a - b);
			double an = 0.5 * (a + b);
			b = Math.sqrt(a * b);
			a = an;
			weight *= 2;
			sum += weight * c * c;
		}
		return Math.PI / (2 * a) * (1 - sum);
	}

	/**
	 * Lift of a subsonic-leading-edge delta panel relative to the supersonic-leading-edge
	 * (Ackeret) value 4/beta, from linear theory: CLa = 2 pi tan(eps) / E(k),
	 * k = sqrt(1 - m^2), m = beta cot(Lambda_LE) = beta tan(eps) (Stewart, "Lift of a delta
	 * wing at supersonic speeds", Q. Appl. Math. 4, 1946; Puckett &amp; Stewart, NACA TN 1424).
	 * The ratio is pi m / (2 E(k)); it tends to 1 at the sonic leading edge.
	 */
	static double subsonicLeadingEdgeLiftRatio(double m) {
		if (m <= 0) {
			return 0.0;
		}
		if (m >= 1) {
			return 1.0;
		}
		return Math.PI * m / (2 * ellipticE(Math.sqrt(1 - m * m)));
	}

	/**
	 * Leading-edge lift ratio used on K1: subsonic-leading-edge delta-wing theory for
	 * m &lt; 0.9, Ackeret (ratio 1) for m &gt; 1.1, and a cubic Hermite bridge in between
	 * that matches value and slope at both ends.
	 *
	 * @param m beta cot(Lambda_LE)
	 * @return ratio of the panel lift slope to the Ackeret value
	 */
	static double leadingEdgeLiftRatio(double m) {
		if (m >= SONIC_LE_HIGH) {
			return 1.0;
		}
		if (m <= SONIC_LE_LOW) {
			return subsonicLeadingEdgeLiftRatio(m);
		}
		double dm = SONIC_LE_HIGH - SONIC_LE_LOW;
		double t = (m - SONIC_LE_LOW) / dm;
		double t2 = t * t;
		double t3 = t2 * t;
		return (2 * t3 - 3 * t2 + 1) * SONIC_LE_RATIO_LOW
				+ (t3 - 2 * t2 + t) * dm * SONIC_LE_SLOPE_LOW
				+ (-2 * t3 + 3 * t2);
	}

	/**
	 * Effective K1 of this fin: the Busemann/Ackeret two-dimensional value 2 / beta times the
	 * linear-theory lift ratio of the finite panel pair, beta C_N,alpha / 4 from
	 * {@link SupersonicFinLift} (tip Mach-cone relief, subsonic-leading-edge lift, and the
	 * slender-wing limit pi A / 2 as beta A goes to zero), for the trapezoid with this fin's aspect
	 * ratio, root and tip chords and leading-edge sweep.
	 * <p>
	 * Before, only a subsonic leading edge reduced K1 (the delta-wing ratio of
	 * {@link #leadingEdgeLiftRatio}) and the panel otherwise carried the two-dimensional 4 / beta
	 * over its whole area. That is exact only for a delta panel; for beta A below about 1 it was
	 * 3-7 times the slender-wing lift and the transonic fin CNa fell steeply from it onto the
	 * similarity value (fuzz round 4, lane D: seeds 9003766, 5028244, 5020622).
	 */
	private double k1Effective(double mach) {
		double k1 = busemannK1(mach);
		// Model-sensitivity knob (AblationConfig); off in production, and setting it raises
		// Warning.ABLATION_ACTIVE. It skips every three-dimensional correction.
		if (info.openrocket.core.aerodynamics.AblationConfig.disableK1Floor) {
			return k1;
		}
		double beta = MathUtil.safeSqrt(mach * mach - 1);
		if (info.openrocket.core.aerodynamics.AblationConfig.finitePanelSupersonicLift
				&& rootChord > MathUtil.EPSILON && span > MathUtil.EPSILON && ar > 0) {
			double tanLE = (chordLead[DIVISIONS - 1] - chordLead[0]) / span;
			double taper = (chordTrail[DIVISIONS - 1] - chordLead[DIVISIONS - 1]) / rootChord;
			return k1 * SupersonicFinLift.betaCNaOver4(beta * ar, ar * tanLE, taper);
		}
		if (!(cosGammaLead > 0 && cosGammaLead < 1)) {
			return k1;
		}
		double sinLE = Math.sqrt(1 - cosGammaLead * cosGammaLead);
		double m = beta * cosGammaLead / sinLE;
		return k1 * leadingEdgeLiftRatio(m);
	}

	/**
	 * Supersonic single-fin CNa (per reference area) at the given Mach and angle of attack.
	 * <p>
	 * The normal force on a thin panel is the pressure difference between its two faces.
	 * With Busemann's Cp = K1 eta + K2 eta^2 + C3 eta^3 on each face, the windward face turns
	 * the flow by +alpha through the oblique shock and the leeward face by -alpha through the
	 * expansion, so
	 * <pre>
	 * CN = Cp(alpha) - Cp(-alpha) = 2 K1 alpha + (C3,shock + C3,isentropic) alpha^3
	 *    = 2 K1 alpha + 2 K3 alpha^3
	 * </pre>
	 * and the K2 terms cancel (see {@link #busemannK3}). The linear part is Ackeret's 4 / beta lift slope of a thin
	 * plate (Ackeret 1925; the C_N,alpha,W = 4 / beta of NACA Report 1307 and NASA TM X-653
	 * eq. 8). Barrowman's form, K1 + K2 alpha + K3 alpha^2, is the windward face alone, half
	 * the panel lift slope.
	 * <p>
	 * On a section whose faces are inclined by theta_s to the chord the faces turn the flow by
	 * theta_s + alpha and theta_s - alpha, and the K2 terms leave 4 K2 theta_s alpha. Integrated
	 * over the chord this is 4 K2 alpha (t_TE - t_LE) / (2 c): it cancels on a closed section
	 * (a double wedge or an airfoil with a sharp trailing edge), but a section that thickens to a
	 * blunt base, such as the single wedge of the Basic Finner, gains lift slope with thickness
	 * (Busemann's second-order theory, "Aerodynamischer Auftrieb bei Ueberschallgeschwindigkeit",
	 * Luftfahrtforschung 12, 1935; Liepmann &amp; Roshko, "Elements of Gasdynamics", 1957, the
	 * second-order thin-airfoil theory of the chapter on two-dimensional supersonic flow). It is
	 * weighted with the same finite-panel ratio as the linear term.
	 */
	private double supersonicCNa1(double mach, double alpha, double ref) {
		double k1 = k1Effective(mach);
		double thicknessTerm = 0;
		double slope = meanFaceSlope();
		if (slope > 0 && info.openrocket.core.aerodynamics.AblationConfig.secondOrderFinThicknessLift) {
			thicknessTerm = 2 * busemannK2(mach) * slope * k1 / busemannK1(mach)
					* thicknessLiftWeight(mach, slope, thicknessDetachmentMach(slope));
		}
		return finArea * 2 * (k1 + thicknessTerm + busemannK3(mach) * pow2(alpha)
				* busemannSeriesWeight(mach, alpha)) / ref;
	}

	/**
	 * Mean inclination of each face to the chord, (t_TE - t_LE) / (2 c), of a section whose
	 * faces open from a sharp leading edge to a blunt trailing edge (a hexagonal or airfoil
	 * section with a stated trailing-edge thickness); zero for sections with parallel faces
	 * (square, rounded) or closed ones.
	 */
	private double meanFaceSlope() {
		if (!(macLength > MathUtil.EPSILON)) {
			return 0;
		}
		if (crossSection != FinSet.CrossSection.HEXAGONAL && crossSection != FinSet.CrossSection.AIRFOIL) {
			return 0;
		}
		if (crossSection == FinSet.CrossSection.HEXAGONAL
				&& (Double.isNaN(leadingEdgeBevelLength) || leadingEdgeBevelLength <= MathUtil.EPSILON)) {
			return 0;
		}
		return trailingEdgeBaseThickness() / (2 * macLength);
	}

	protected double calculateFinCNa1(FlightConditions conditions) {
		return calculateFinCNa1(conditions, conditions.getMach());
	}

	/**
	 * Single-fin CNa (per reference area) at the given Mach number, which may be the local
	 * Mach at the fin station rather than the freestream value in {@code conditions}.
	 */
	protected double calculateFinCNa1(FlightConditions conditions, double mach) {
		double ref = conditions.getRefArea();
		double alpha = MathUtil.min(conditions.getAOA(),
				Math.PI - conditions.getAOA(), STALL_ANGLE);

		if (finArea < MathUtil.EPSILON || span < MathUtil.EPSILON || cosGamma < MathUtil.EPSILON) {
			return 0;
		}

		double cna1;
		double machSupersonic = supersonicAnchorMach();

		// Subsonic case
		if (mach <= CNA_SUBSONIC) {
			cna1 = 2 * Math.PI * pow2(span) / (1 + MathUtil.safeSqrt(1 + (1 - pow2(mach)) *
					pow2(pow2(span) / (finArea * cosGamma)))) / ref;
		}
		// Supersonic case
		else if (mach >= machSupersonic) {
			cna1 = supersonicCNa1(mach, alpha, ref);
		}
		// Transonic case, interpolate
		else {
			double subV, superV;
			double subD, superD;

			double sq = MathUtil.safeSqrt(1 + (1 - pow2(CNA_SUBSONIC)) * pow2(span * span / (finArea * cosGamma)));
			subV = 2 * Math.PI * pow2(span) / ref / (1 + sq);
			subD = 2 * CNA_SUBSONIC * Math.PI * pow(span, 6) / (pow2(finArea * cosGamma) * ref *
					sq * pow2(1 + sq));

			superV = supersonicCNa1(machSupersonic, alpha, ref);
			// d/dM of the full supersonic value (K1 + K2 alpha + K3 alpha^2), so the slope
			// also matches at nonzero alpha; dK1/dM equals Barrowman's -2M/beta^3 for an
			// unswept fin
			double h = 1e-5;
			superD = (supersonicCNa1(machSupersonic + h, alpha, ref)
					- supersonicCNa1(machSupersonic - h, alpha, ref)) / (2 * h);

			// Cubic Hermite matching value and slope at both ends. Barrowman's quartic also
			// forced a zero second derivative at M 0.9, which has no physical basis and makes
			// the curve overshoot and then fall steeply on swept fins.
			double dm = machSupersonic - CNA_SUBSONIC;
			double t = (mach - CNA_SUBSONIC) / dm;
			double t2 = t * t;
			double t3 = t2 * t;
			cna1 = (2 * t3 - 3 * t2 + 1) * subV + (t3 - 2 * t2 + t) * dm * subD
					+ (-2 * t3 + 3 * t2) * superV + (t3 - t2) * dm * superD;
		}

		return applyTransonicSimilarity(cna1, mach, ref);
	}

	/**
	 * Phase 6h: ESDU transonic similarity correction.
	 * <p>
	 * Where K_trans lies in [-2, +3] the universal-curve model replaces the linear-theory
	 * value. For a wing of finite span the transonic similarity rules (Spreiter, NACA
	 * Report 1153) keep K_trans = (M^2 - 1) / (t/c)^(2/3) in freestream Mach and streamwise
	 * thickness, with aspect ratio and sweep entering as separate parameters, A (t/c)^(1/3)
	 * and tan(Lambda) / (t/c)^(1/3). Sweep is therefore carried by the peak CNa
	 * (Helmbold-Diederich with the mid-chord sweep), not by K_trans. Forming K_trans from
	 * the sweep-normal Mach instead, as simple-sweep theory does for an infinite wing, puts
	 * a spurious second transonic peak at M = 1/cos(Lambda) on low-aspect-ratio swept fins;
	 * for the TM X-653 delta fin that is more than twice the linear-theory lift at M 1.7.
	 * <p>
	 * The override is weighted in K_trans by {@link TransonicSimilarity#onsetWeight} and
	 * {@link TransonicSimilarity#decayWeight}, faded in over M 0.9-1.3
	 * ({@code TS_MACH_START}-{@code TS_MACH_FULL}) and faded in over t/c 0.005-0.015, all
	 * smoothsteps (C1), so the CNa has no step in Mach or thickness. The Mach fade and the
	 * K_trans decay overlap near M 1: the Mach weight is only 0.156 at M 1.0, so most of the
	 * similarity peak at K_trans = 0 is suppressed. The override has faded out by
	 * K_trans = 8, which is M 1.33 for t/c = 0.03 and M 1.72 for t/c = 0.12.
	 * <p>
	 * With the finite-panel supersonic lift ({@code AblationConfig.finitePanelSupersonicLift})
	 * the override is not applied. It exists to pull down the cubic bridge onto the
	 * two-dimensional Ackeret slope at M 1.5, which exceeds the finite-panel value of a
	 * low-aspect-ratio fin (1.29 times for the Basic Finner panel, beta A = 2.2) and makes the
	 * bridge overshoot the transonic band. The finite-panel slope is itself a transonic
	 * similarity law: beta C_N,alpha / 4 depends on beta A = K_trans^(1/2) A tau^(1/3),
	 * A tan(Lambda) and the taper ratio, the form Spreiter's rules require (NACA Report 1153),
	 * and it tends to the slender-wing pi A / 2 (Jones, NACA Report 835) as M tends to 1, the
	 * sonic value those rules give for a small A tau^(1/3). The universal curve h(K_trans) has no
	 * traceable source (it came with the original transonic model without one) and ignores
	 * A tau^(1/3). On the Basic Finner (A tau^(1/3) = 0.86) it is 0.62 of the slender-wing value
	 * at M 1.25, while the six transonic range shots at M 1.06-1.38 (ADA636861) are 0.90-1.02
	 * times the finite-panel linear-theory panel lift with the slender-body interference
	 * factors. The bridge between Diederich's value at M 0.9 and the finite-panel value at
	 * M 1.5 is then used as it is.
	 */
	private double applyTransonicSimilarity(double cna1, double mach, double ref) {
		if (macLength <= MathUtil.EPSILON
				|| info.openrocket.core.aerodynamics.AblationConfig.finitePanelSupersonicLift) {
			return cna1;
		}
		double wMach = smoothstep((mach - TS_MACH_START) / (TS_MACH_FULL - TS_MACH_START));
		double thicknessRatio = thickness / macLength;
		// Thickness fade instead of a hard t/c cutoff, so CNa does not jump as t/c crosses it
		double wThick = smoothstep((thicknessRatio - TS_THICKNESS_START) / (TS_THICKNESS_FULL - TS_THICKNESS_START));
		if (wMach <= 0 || wThick <= 0) {
			return cna1;
		}
		double kTrans = TransonicSimilarity.computeKTrans(mach, thicknessRatio, 0.0);
		double onset = wMach * wThick * TransonicSimilarity.onsetWeight(kTrans);
		if (onset <= 0) {
			return cna1;
		}
		double decay = TransonicSimilarity.decayWeight(kTrans);

		// cnaPeak is CLα per unit fin area; cna1 is per unit reference area.
		double cosMid = MathUtil.clamp(cosGamma, 0.0, 1.0);
		double cnaPeak = TransonicSimilarity.computeCNaPeak(ar, thicknessRatio, cosMid);
		double cnaTransonic = cnaPeak * TransonicSimilarity.universalCurve(kTrans) * finArea / ref;

		return cna1 + onset * decay * (cnaTransonic - cna1);
	}

	private double calculateDampingMoment(FlightConditions conditions) {
		double rollRate = conditions.getRollRate();

		if (Math.abs(rollRate) < 0.1)
			return 0;

		double vel = conditions.getVelocity();
		if (vel < 1e-6)
			return 0.0;

		double mach = conditions.getMach();
		double absRate = Math.abs(rollRate);

		/*
		 * At low speeds and relatively large roll rates (i.e. near apogee) the
		 * fin tips rotate well above stall angle. In this case sum the chords
		 * separately.
		 */
		if (absRate * (bodyRadius + span) / vel > 15 * Math.PI / 180) {
			double sum = 0;
			for (int i = 0; i < DIVISIONS; i++) {
				double dist = bodyRadius + span * i / DIVISIONS;
				double aoa = Math.min(absRate * dist / vel, 15 * Math.PI / 180);
				sum += chordLength[i] * dist * aoa;
			}
			sum = sum * (span / DIVISIONS) * 2 * Math.PI / conditions.getBeta() /
					(conditions.getRefArea() * conditions.getRefLength());

			return MathUtil.sign(rollRate) * sum;
		}

		if (mach <= CNA_SUBSONIC) {
			return subsonicDampingMoment(conditions, rollRate, vel, conditions.getBeta());
		}
		if (mach >= CNA_SUPERSONIC) {
			return supersonicDampingMoment(conditions, rollRate, vel, mach);
		}

		// Transonic: linear interpolation between the two branches, each evaluated at the
		// Mach number it is interpolated from, so the result is continuous at both ends.
		double subsonic = subsonicDampingMoment(conditions, rollRate, vel,
				MathUtil.safeSqrt(1 - pow2(CNA_SUBSONIC)));
		double supersonic = supersonicDampingMoment(conditions, rollRate, vel, CNA_SUPERSONIC);

		return subsonic * (CNA_SUPERSONIC - mach) / (CNA_SUPERSONIC - CNA_SUBSONIC) +
				supersonic * (mach - CNA_SUBSONIC) / (CNA_SUPERSONIC - CNA_SUBSONIC);
	}

	private double subsonicDampingMoment(FlightConditions conditions, double rollRate, double vel,
			double beta) {
		return 2 * Math.PI * rollRate * rollSum /
				(conditions.getRefArea() * conditions.getRefLength() * vel * beta);
	}

	private double supersonicDampingMoment(FlightConditions conditions, double rollRate, double vel,
			double mach) {
		double k1 = busemannK1(mach);
		double k3 = busemannK3(mach);

		// Phase 11b: Mach cone limits effective fin span for roll damping
		// span_eff = min(span, c_root * sqrt(M^2 - 1))
		double spanEff = span;
		if (rootChord > MathUtil.EPSILON) {
			double machConeSpan = rootChord * Math.sqrt(mach * mach - 1.0);
			spanEff = Math.min(span, machConeSpan);
		}

		double sum = 0;

		for (int i = 0; i < DIVISIONS; i++) {
			double y = i * span / (DIVISIONS - 1);
			if (y > spanEff) {
				break; // beyond effective span
			}
			double angle = rollRate * (bodyRadius + y) / vel;

			// Both faces of the strip, as in supersonicCNa1: 2 K1 eta + 2 K3 eta^3
			sum += 2 * (k1 * angle + k3 * angle * angle * angle)
					* chordLength[i] * (bodyRadius + y);
		}

		return sum * span / (DIVISIONS - 1) /
				(conditions.getRefArea() * conditions.getRefLength());
	}

	/**
	 * A beta (fin aspect ratio times sqrt(M^2 - 1)) at and below which the supersonic
	 * fin CP is held at the quarter chord.
	 * <p>
	 * Barrowman's empirical supersonic CP, (A beta - 0.67) / (2 A beta - 1) of the MAC
	 * (Barrowman 1967, eq. 3-35), is a fit for A beta of order one and above, where it runs
	 * from 1/3 of the chord at A beta = 1 to the Ackeret mid-chord as A beta grows. Below
	 * 0.84 it puts the CP ahead of the quarter chord, at the leading edge at 0.67, and at
	 * +-infinity at 0.5, where it is singular. Low-aspect-ratio fins (strakes, long-chord
	 * elliptical fins) reach that range at low supersonic Mach: fuzz campaign seeds
	 * 1000060 and 1000764 put the whole rocket's CP 1 to 10 rocket lengths ahead of the nose
	 * and Cmq at -3e7. The singularity also entered the transonic polynomial through f(2),
	 * whose closed-form coefficients carry the factor 1 / (1 - 2 sqrt(3) A)^2.
	 * <p>
	 * As A beta goes to zero, supersonic linear theory reduces to slender-wing theory
	 * (R.T. Jones, NACA Report 835), which does not depend on Mach number, so the CP must
	 * tend to the low-speed value, the quarter chord used below M 0.5. The formula equals
	 * 0.25 at A beta = 0.84, so holding 0.25 below it keeps the CP continuous in Mach and
	 * aspect ratio and leaves every fin with A beta above 0.84 exactly as before.
	 */
	private static final double SLENDER_AR_BETA = 0.84;

	/**
	 * Return the relative position of the CP along the mean aerodynamic chord.
	 * Below mach 0.5 it is at the quarter chord, above mach 2 calculated using an
	 * empirical formula, between these two using an interpolation polynomial.
	 *
	 * @param m Mach number used
	 * @return CP position along the MAC
	 */
	private double calculateCPPos(double m) {
		if (m <= 0.5) {
			// At subsonic speeds CP at quarter chord
			return 0.25;
		}
		if (m >= 2) {
			// At supersonic speeds use empirical formula
			double beta = MathUtil.safeSqrt(m * m - 1);
			if (ar * beta <= SLENDER_AR_BETA) {
				return 0.25;
			}
			return (ar * beta - 0.67) / (2 * ar * beta - 1);
		}

		// In between use interpolation polynomial
		double x = 1.0;
		double val = 0;

		for (double v : poly) {
			val += v * x;
			x *= m;
		}

		return val;
	}

	/**
	 * Calculate CP position interpolation polynomial coefficients from the
	 * fin geometry. This is a fifth order polynomial that satisfies
	 * 
	 * p(0.5)=0.25
	 * p'(0.5)=0
	 * p(2) = f(2)
	 * p'(2) = f'(2)
	 * p''(2) = 0
	 * p'''(2) = 0
	 * 
	 * where f(M) = (ar*sqrt(M^2-1) - 0.67) / (2*ar*sqrt(M^2-1) - 1).
	 * 
	 * The values were calculated analytically in Mathematica. The coefficients
	 * are used as poly[0] + poly[1]*x + poly[2]*x^2 + ...
	 */
	private void calculatePoly() {
		if (ar * Math.sqrt(3) <= SLENDER_AR_BETA) {
			// f(2) is the slender-wing quarter chord (see SLENDER_AR_BETA), and so is the
			// polynomial: p(0.5) = p(2) = 0.25 with zero slopes.
			java.util.Arrays.fill(poly, 0);
			poly[0] = 0.25;
			return;
		}
		double denom = pow2(1 - 3.4641 * ar); // common denominator

		poly[5] = (-1.58025 * (-0.728769 + ar) * (-0.192105 + ar)) / denom;
		poly[4] = (12.8395 * (-0.725688 + ar) * (-0.19292 + ar)) / denom;
		poly[3] = (-39.5062 * (-0.72074 + ar) * (-0.194245 + ar)) / denom;
		poly[2] = (55.3086 * (-0.711482 + ar) * (-0.196772 + ar)) / denom;
		poly[1] = (-31.6049 * (-0.705375 + ar) * (-0.198476 + ar)) / denom;
		poly[0] = (9.16049 * (-0.588838 + ar) * (-0.20624 + ar)) / denom;
	}

	/**
	 * Compute the effective chord ratio due to SBLI separation at supersonic
	 * speeds.
	 * <p>
	 * The reduction fades in over M 1.2-1.4 and, through the ratio of the imposed shock
	 * pressure rise to the incipient-separation value, over the onset of separation, so the
	 * fin CNa stays continuous in Mach.
	 *
	 * @param conditions flight conditions
	 * @param mach       Mach number at the fin station
	 * @return ratio of effective chord to nominal chord (1.0 = no reduction)
	 */
	private double computeSBLIChordReduction(FlightConditions conditions, double mach) {
		double onset = smoothstep((mach - SBLI_MACH_MIN) / (SBLI_MACH_FULL - SBLI_MACH_MIN));
		if (onset <= 0 || thickness < MathUtil.EPSILON || macLength < MathUtil.EPSILON) {
			return 1.0;
		}

		double velocity = conditions.getVelocity();
		double kinVisc = conditions.getAtmosphericConditions().getKinematicViscosity();
		if (kinVisc <= 0.0 || velocity <= 0.0) {
			return 1.0;
		}

		double reX = velocity * xFinFromNose / kinVisc;
		if (reX < 1.0e4) {
			return 1.0;
		}

		double cfLocal = 0.027 / Math.pow(reX, 1.0 / 7.0);

		double thetaFin = Math.atan(thickness / (2.0 * macLength));
		double beta = Math.sqrt(mach * mach - 1.0);
		double cpShock = 2.0 * thetaFin / beta;

		double cpCritical = FreeInteractionSBLI.cpCritical(mach, cfLocal);
		double separation = smoothstep((cpShock / cpCritical - 1.0) / (SBLI_SEPARATION_FULL - 1.0));
		if (separation <= 0) {
			return 1.0;
		}

		double thetaBL = FreeInteractionSBLI.estimateMomentumThickness(xFinFromNose, reX);
		double lSep = FreeInteractionSBLI.separationLength(mach, cfLocal, thetaBL);

		double effectiveChord = Math.max(macLength - lSep, 0.1 * macLength);

		return 1.0 - onset * separation * (1.0 - effectiveChord / macLength);
	}

	@Override
	public double calculateFrictionCD(FlightConditions conditions, double componentCf, WarningSet warnings) {
		// a fin with 0 area contributes no drag
		if (finArea < MathUtil.EPSILON || macLength < MathUtil.EPSILON) {
			return 0.0;
		}

		double sRef = conditions.getRefArea();
		double cd = componentCf * (1 + 2 * thickness / macLength) * 2 * finArea / sRef;

		// Fin-body junction (interference) drag, per fin; the caller multiplies by the
		// number of fin instances.
		if (sRef > MathUtil.EPSILON) {
			cd += junctionDragArea(thickness, rootChord) / sRef;
		}

		return cd;
	}

	/**
	 * Interference drag area D/q of one wing-wall junction: Hoerner, "Fluid-Dynamic Drag" (1965),
	 * p. 8-10, Eq. 12 (Fig. 23), on the thickness area t^2,
	 * <pre>
	 *   C_Dt = D / (q t^2) = 0.75 (t/c) - 0.0003 / (t/c)^2
	 * </pre>
	 * fitted to junction tests at boundary-layer thickness delta/c ~ 10%. It is negative below
	 * t/c ~ 7.4%, which Hoerner attributes to the reduced dynamic pressure inside the wall boundary
	 * layer; it is floored at zero here rather than credited as a drag reduction. This replaces an
	 * earlier 0.28 (t/c)^0.33 c t Cf term that was attributed to Hoerner but is not in the book.
	 *
	 * @param thickness root thickness t (m)
	 * @param rootChord root chord c (m)
	 * @return junction drag area D/q (m^2), never negative
	 */
	static double junctionDragArea(double thickness, double rootChord) {
		if (rootChord <= MathUtil.EPSILON || thickness <= 0) {
			return 0.0;
		}
		double tc = thickness / rootChord;
		double cdt = 0.75 * tc - 0.0003 / (tc * tc);
		return Math.max(0.0, cdt) * thickness * thickness;
	}

	/** The fin boundary layer starts at the fin leading edge; the MAC is its characteristic length. */
	@Override
	public double getFrictionReferenceLength() {
		return macLength;
	}
	/** Half-angle below which a double-wedge leading edge is treated as aerodynamically sharp. */
	private static final double HEX_LE_SHARP_HALF_ANGLE = Math.toRadians(5.0);
	/**
	 * LE-normal Mach at which the blunt-edge term is fully active (blended in from 1.0).
	 * <p>
	 * Chosen for stepper stability, not to tune any result. At 1.05 the ramp spanned only
	 * dM ~ 0.08 in freestream Mach for a 53 deg swept fin, and since the term itself is
	 * O(0.1) in Cd that produced a visible step in Cd(M) -- caught by
	 * {@code HexagonalFinLeadingEdgeTest.noStepAcrossTheActivationBoundary}. 1.15 spreads it
	 * over dM ~ 0.25, comparable to the other regime blends in this code base (fin wave drag
	 * 0.9-1.2, beta 0.95-1.05, base drag 0.85-1.3). The lower end stays pinned at M_n = 1.0,
	 * so a subsonic leading edge still contributes exactly zero.
	 */
	private static final double HEX_LE_MACH_FULL = 1.15;
	/** Detachment margin over which the term is blended in, as a multiple of theta_max. */
	private static final double HEX_LE_DETACH_BLEND = 1.20;

	/**
	 * Maximum attached-shock deflection angle theta_max(M) for gamma = 1.4 (NACA Report 1135),
	 * tabulated once from {@link ObliqueShockSolver#maxDeflectionAngle(double)} and linearly
	 * interpolated, so the drag model does not run a golden-section search on every call.
	 */
	static final class ThetaMaxTable {
		private static final double M_MIN = 1.0;
		private static final double M_MAX = 20.0;
		private static final double DM = 0.01;
		private static final double[] THETA_MAX;

		static {
			int n = (int) Math.round((M_MAX - M_MIN) / DM) + 1;
			THETA_MAX = new double[n];
			for (int i = 0; i < n; i++) {
				THETA_MAX[i] = ObliqueShockSolver.maxDeflectionAngle(M_MIN + i * DM);
			}
		}

		static double get(double mach) {
			if (mach <= M_MIN) {
				return 0.0;
			}
			double pos = (Math.min(mach, M_MAX) - M_MIN) / DM;
			int i = Math.min((int) pos, THETA_MAX.length - 2);
			double f = pos - i;
			return THETA_MAX[i] + f * (THETA_MAX[i + 1] - THETA_MAX[i]);
		}
	}

	/**
	 * Leading-edge wave drag for a HEXAGONAL (double-wedge) fin whose edge is blunt enough
	 * to run a detached bow shock.
	 * <p>
	 * This branch used to return zero unconditionally, on the stated assumption that a
	 * double-wedge edge is sharp -- "the thin wedge angles typical of supersonic fin stock
	 * (&lt; 5 deg)". That holds for machined airfoil stock but not for fins cut from plate and
	 * chamfered: A-601 Kinsel carries 0.25 in fins with a 0.125 in bevel, a 45 deg half-angle,
	 * nine times the assumed limit. The cross-section enum alone cannot distinguish the two,
	 * which is why {@link FinSet#getLeadingEdgeBevelLength()} was added.
	 * <p>
	 * Where the bevel length is unknown the original sharp-edge assumption is kept, so this
	 * changes nothing for rockets that do not supply it.
	 * <p>
	 * Model: simple-sweep theory reduces the problem to the leading-edge-normal plane
	 * (R.T. Jones, NACA Report 863), giving M_n = M cos(Lambda) and a normal wedge half-angle
	 * atan(tan(theta)/cos(Lambda)). If that wedge exceeds the maximum deflection for an
	 * attached oblique shock (NACA Report 1135 theta-beta-M relation) the shock stands off and
	 * the edge behaves as a blunt body, so modified Newtonian applies:
	 * {@code Cp = Cp_max(M_n) sin^2(theta_n)}, with Cp_max from the Rayleigh pitot formula --
	 * the same stagnation coefficient the SQUARE branch uses. Attached wedges return zero here
	 * because their compression is carried by the linear-theory thickness term. That term is
	 * kept when the shock detaches, so only the excess of the Newtonian value over it is
	 * returned, weighted by the detachment ramp; the leading-edge drag never falls below the
	 * attached-wedge value.
	 * <p>
	 * The caller applies the {@code cos^2(Lambda)} sweep factor and the span*thickness
	 * reference-area scaling, exactly as for the ROUNDED branch, so the two blunt-edge paths
	 * stay dimensionally consistent.
	 *
	 * @param mach freestream Mach number
	 * @return leading-edge pressure coefficient, referenced as for the other branches
	 */
	private double hexagonalLeadingEdgeCD(double mach) {
		double weight = hexagonalLeadingEdgeDetachedWeight(mach);
		if (weight <= 0) {
			return 0.0;
		}
		double machNormal = mach * cosGammaLead;
		double thetaNormal = Math.atan(Math.tan(hexagonalLeadingEdgeHalfAngle()) / cosGammaLead);
		double cpMax = BarrowmanDragCalculator.calculateStagnationCD(machNormal);
		double blunt = cpMax * pow2(Math.sin(thetaNormal));
		// A detached bow shock is locally normal ahead of the edge, and the pressure behind it
		// exceeds the attached oblique-shock value (NACA Report 1135), so detachment raises,
		// not lowers, the edge drag. Hence the linear wedge term stays in the wave drag and
		// only the excess of the Newtonian value over it is added here. The caller
		// multiplies by cos^2(Lambda_LE).
		double wedge = hexagonalWedgeLeadingEdgeCD(mach) / pow2(cosGammaLead);
		return Math.max(0.0, blunt - wedge) * weight;
	}

	/** Leading-edge wedge half-angle from the bevel length, or NaN when the bevel is unknown. */
	private double hexagonalLeadingEdgeHalfAngle() {
		if (Double.isNaN(leadingEdgeBevelLength) || leadingEdgeBevelLength <= MathUtil.EPSILON
				|| thickness <= MathUtil.EPSILON) {
			return Double.NaN;
		}
		return Math.atan((thickness / 2.0) / leadingEdgeBevelLength);
	}

	/**
	 * Weight in [0, 1] with which the leading edge is treated as a detached blunt edge rather
	 * than an attached linear-theory wedge. Zero for an unknown or sharp bevel and for a
	 * subsonic leading edge.
	 * <p>
	 * Two continuity ramps. Neither is physics: they exist so that Cd(M) has no step,
	 * which the trajectory stepper requires. Both are one-sided and vanish well before
	 * any subsonic condition.
	 */
	private double hexagonalLeadingEdgeDetachedWeight(double mach) {
		double halfAngle = hexagonalLeadingEdgeHalfAngle();
		if (Double.isNaN(halfAngle) || halfAngle <= HEX_LE_SHARP_HALF_ANGLE
				|| Double.isNaN(cosGammaLead) || cosGammaLead <= 0) {
			return 0.0;
		}

		// Leading-edge-normal Mach. A subsonic leading edge carries no bow shock, so the term
		// is identically zero there - this is what keeps every subsonic flight untouched.
		double machNormal = mach * cosGammaLead;
		if (machNormal <= 1.0) {
			return 0.0;
		}

		double thetaNormal = Math.atan(Math.tan(halfAngle) / cosGammaLead);
		double thetaMax = ThetaMaxTable.get(machNormal);
		if (thetaNormal <= thetaMax) {
			return 0.0; // attached oblique shock; carried by the linear-theory term
		}

		double machRamp = smoothstep((machNormal - 1.0) / (HEX_LE_MACH_FULL - 1.0));
		double detachRamp = thetaMax > MathUtil.EPSILON
				? smoothstep((thetaNormal / thetaMax - 1.0) / (HEX_LE_DETACH_BLEND - 1.0))
				: 1.0;
		return machRamp * detachRamp;
	}

	/** Clamped cubic smoothstep on [0,1]. */
	private static double smoothstep(double t) {
		double x = MathUtil.clamp(t, 0.0, 1.0);
		return x * x * (3.0 - 2.0 * x);
	}


	@Override
	public double calculatePressureCD(FlightConditions conditions,
			double stagnationCD, double baseCD, WarningSet warnings) {

		// a fin with 0 area contributes no drag
		if (finArea < MathUtil.EPSILON) {
			return 0.0;
		}

		double mach = conditions.getMach();
		double cd = 0;


		// ---- Leading-edge bluntness / pressure fore-drag ----
		// For ROUNDED: upstream's round-LE formula, the front half of a cylinder of diameter t
		// in cross flow. For AIRFOIL the same up to M 0.8, then the nose of the section's own
		// radius (airfoilLeadingEdgeCD). Referenced to span * thickness area.
		// For SQUARE: stagnation coefficient (normal shock at blunt leading edge).
		// For HEXAGONAL: zero for a sharp or attached-shock wedge, whose drag is in the
		// thickness wave drag below; a detached (blunt) bevel is handled by
		// hexagonalLeadingEdgeCD.
		if (isSharpBiconvex()) {
			// Sharp biconvex: no round-nose term; its edge drag is in the K = 16/3 wave drag
			// below, plus the stated edge radius, if any.
			cd = 0;
		} else if (crossSection == FinSet.CrossSection.AIRFOIL) {
			cd = airfoilLeadingEdgeCD(mach);
		} else if (crossSection == FinSet.CrossSection.ROUNDED) {
			cd = roundEdgeCylinderCD(mach);
		} else if (crossSection == FinSet.CrossSection.SQUARE) {
			cd = stagnationCD;
		} else if (crossSection == FinSet.CrossSection.HEXAGONAL) {
			cd = hexagonalLeadingEdgeCD(mach);
		} else {
			throw new UnsupportedOperationException("Unsupported fin profile: " + crossSection);
		}
		cd += leadingEdgeRadiusCD(mach);

		// Slanted leading-edge sweep correction
		cd *= pow2(cosGammaLead);

		// Scale to correct reference area (leading-edge area: span * thickness)
		cd *= span * thickness / conditions.getRefArea();

		// ---- Phase 2c: supersonic thin-airfoil wave drag ----
		// Applies to AIRFOIL and HEXAGONAL cross-sections whose tapered
		// thickness profiles generate oblique-shock wave drag. SQUARE fins are
		// excluded because their flat surfaces produce zero linear-theory wave drag; the
		// stagnation term above already captures the SQUARE leading-edge normal-shock
		// drag. ROUNDED is a plate with round edges and is excluded for the same reason
		// (AblationConfig.roundedFinPlateSection): its only forward-facing surface is the
		// round edge, charged above. See waveDragPlanformCD.
		//
		// Blended C1-continuously from zero at M = WAVE_DRAG_LOW to the supersonic
		// value at M = WAVE_DRAG_HIGH via a cubic Hermite spline, matching
		// both value and slope at the supersonic boundary.
		if ((crossSection == FinSet.CrossSection.AIRFOIL ||
				(crossSection == FinSet.CrossSection.ROUNDED && !AblationConfig.roundedFinPlateSection) ||
				crossSection == FinSet.CrossSection.HEXAGONAL) &&
				macLength > MathUtil.EPSILON && thickness > 0) {

			double waveCdPlanform; // wave drag, referenced to planform area

			if (mach >= WAVE_DRAG_HIGH) {
				waveCdPlanform = waveDragPlanformCD(mach);

			} else if (AblationConfig.transonicFinWaveDrag) {
				waveCdPlanform = transonicWaveDragPlanformCD(mach);

			} else if (mach > WAVE_DRAG_LOW) {
				// Transonic blend: cubic Hermite from (WAVE_LOW, 0, 0) to (WAVE_HIGH, f, f')
				double fHigh = waveDragPlanformCD(WAVE_DRAG_HIGH);
				// Numerical slope at the blend boundary
				double fHighPlus = waveDragPlanformCD(WAVE_DRAG_HIGH + 0.01);
				double dfHigh = (fHighPlus - fHigh) / 0.01;

				double dm = WAVE_DRAG_HIGH - WAVE_DRAG_LOW;
				double t = (mach - WAVE_DRAG_LOW) / dm;
				double t2 = t * t;
				double t3 = t2 * t;

				// Cubic Hermite basis: h01*fHigh + h11*dm*dfHigh (f0=0, df0=0)
				double h01 = -2 * t3 + 3 * t2;
				double h11 = t3 - t2;
				waveCdPlanform = h01 * fHigh + h11 * dm * dfHigh;

			} else {
				waveCdPlanform = 0.0;
			}

			// Scale planform-area Cdw to body reference area
			cd += waveCdPlanform * finArea / conditions.getRefArea();
		}

		return cd;
	}

	// ==================== Transonic thickness wave drag ====================

	/** Highest Mach number of the subsonic regime kept as upstream OpenRocket's (no wave drag). */
	private static final double SUBSONIC_PARITY_MACH = 0.8;

	/** Mach number just above 1 at which linear theory's sonic limit is evaluated. */
	private static final double WAVE_SONIC_LIMIT_MACH = 1.0 + 1e-3;

	/**
	 * Thickness wave drag between the onset of the drag rise and M 1.2, referenced to the
	 * planform area ({@link AblationConfig#transonicFinWaveDrag}).
	 * <ul>
	 * <li>At M = 1 the fin carries the sonic value W1, the smaller of linear theory's limit as M
	 * approaches 1 from above and the transonic-similarity value of an unswept wing of the same
	 * aspect ratio and thickness ({@link TransonicFinWaveDrag#sonicPlanformCD}), scaled from the
	 * chart's section family to this section by the ratio of their linear-theory drags at M 1.2.
	 * A swept edge is subsonic just above M = 1, so linear theory has a finite limit there,
	 * K (t/c)^2 cot(Lambda_LE) (DATCOM Eq. 4.1.5.1-l); for an unswept edge it is singular and the
	 * similarity value applies.</li>
	 * <li>Below M = 1 the drag is W1 times the subsonic flank of the transonic similarity
	 * function, normalised at M = 1 ({@link TransonicFinWaveDrag#riseFactor}); zero below the
	 * onset of the rise, and zero at and below M 0.8, the subsonic regime this code keeps as
	 * upstream's (only fins thicker than about 6 % of the chord start the rise below M 0.8; for
	 * them the flank is taken up from its M 0.8 value).</li>
	 * <li>From M = 1 to M 1.2 (the end of DATCOM's transonic range) a cubic Hermite joins W1,
	 * with zero slope, to linear theory's value and slope at M 1.2.</li>
	 * </ul>
	 * The data this reproduces: swept thin fins reach their supersonic wave drag at M = 1, as in
	 * Welsh's 60 deg delta wings (NACA TN 3650, Figs. 5-6: the 6 % double wedge rises from M 0.92
	 * to its supersonic level at M 1.0 and stays there to M 1.6) and the NACA RM-10 (TN 3320,
	 * Fig. 7: the drag peak at M 1.04). The former blend, zero at M 0.9 to the linear-theory value
	 * at M 1.2, gave such fins a quarter of it at M 1.0.
	 */
	double transonicWaveDragPlanformCD(double mach) {
		if (AblationConfig.disableDatcomFinWaveDrag || !(macLength > MathUtil.EPSILON) || !(thickness > 0)) {
			return 0.0;
		}
		if (mach <= SUBSONIC_PARITY_MACH) {
			return 0.0;
		}
		double tau = thickness / macLength;
		double a = (ar > 0 ? ar : 0.0) * Math.cbrt(tau);
		double sonic = sonicWaveDragPlanformCD(tau, a);
		if (mach <= 1.0) {
			// Fins thicker than about 6 % start the rise below M 0.8, where this code keeps upstream
			// OpenRocket's subsonic drag; the flank is taken up from its value at M 0.8.
			double r0 = TransonicFinWaveDrag.riseFactor(SUBSONIC_PARITY_MACH, tau, a);
			double r = TransonicFinWaveDrag.riseFactor(mach, tau, a);
			return sonic * (r0 > 0 ? Math.max(0.0, (r - r0) / (1.0 - r0)) : r);
		}
		double fHigh = waveDragPlanformCD(WAVE_DRAG_HIGH);
		double dfHigh = (waveDragPlanformCD(WAVE_DRAG_HIGH + 0.01) - fHigh) / 0.01;
		double dm = WAVE_DRAG_HIGH - 1.0;
		double t = (mach - 1.0) / dm;
		double t2 = t * t;
		double t3 = t2 * t;
		return (2 * t3 - 3 * t2 + 1) * sonic + (-2 * t3 + 3 * t2) * fHigh + (t3 - t2) * dm * dfHigh;
	}

	/** Sonic wave drag W1 of {@link #transonicWaveDragPlanformCD}, on the planform area. */
	private double sonicWaveDragPlanformCD(double tau, double a) {
		// Linear theory's sonic value: the simple-sweep limit K (t/c)^2 cot(Lambda_LE) with which this law
		// was validated (TN 3650, the RM-10), and with the area rule (AblationConfig.finWaveDragAreaRule)
		// not below the supersonic drag at the hand-over: in both data sets the drag at M 1.0-1.05 is at
		// least its M 1.2 level (TN 3650 Figs. 5-6; TN 3320 Fig. 7). The area rule's own M -> 1 limit,
		// the slender-wing drag of the fin alone, is not used: near M 1 the fins' and the body's area
		// distributions interact (the transonic area rule), which a fin-alone value does not represent.
		double linear = simpleSweepWaveDragPlanformCD(WAVE_SONIC_LIMIT_MACH);
		if (AblationConfig.finWaveDragAreaRule) {
			linear = Math.max(linear, waveDragPlanformCD(WAVE_DRAG_HIGH));
		}
		double beta = Math.sqrt(WAVE_DRAG_HIGH * WAVE_DRAG_HIGH - 1.0);
		double biconvex = 16.0 / 3.0 * tau * tau
				* sweptWaveDragFactor(beta, Math.min(1.0, cosGammaLead)) / beta;
		// Section-only scaling: the simple-sweep drag of this section over that of a biconvex arc
		double sectionScale = biconvex > 0 ? simpleSweepWaveDragPlanformCD(WAVE_DRAG_HIGH) / biconvex : 0.0;
		double similarity = sectionScale * TransonicFinWaveDrag.sonicPlanformCD(tau, a);
		return Math.min(linear, similarity);
	}

	// ==================== Supersonic thickness wave drag ====================

	/** Upper end, in m = beta cot(Lambda_LE), of the bridge across the sonic leading edge. */
	private static final double WAVE_SONIC_LE_HIGH = 1.5;

	/** Chordwise stations of the polygon inscribed in a biconvex (circular-arc) section. */
	private static final double[] BICONVEX_FRACTION = { 0, 1.0 / 6, 2.0 / 6, 3.0 / 6, 4.0 / 6, 5.0 / 6, 1 };
	/** Biconvex thickness 4 f (1 - f) at {@link #BICONVEX_FRACTION}, as a fraction of the maximum. */
	private static final double[] BICONVEX_THICKNESS = { 0, 5.0 / 9, 8.0 / 9, 1, 8.0 / 9, 5.0 / 9, 0 };
	/** Two-dimensional section factor of a biconvex arc, K = c Integral (dt/dx)^2 dx / t^2. */
	private static final double BICONVEX_SECTION_FACTOR = 16.0 / 3.0;

	/**
	 * Supersonic thickness wave drag of the fin, referenced to its planform area.
	 * <p>
	 * With {@link AblationConfig#finWaveDragAreaRule} (the default) this is the linear-theory drag
	 * of the actual planform and section by the supersonic area rule, its edge-sonic kinks
	 * averaged over the band where the linearisation fails ({@link FinThicknessWaveDrag}): the
	 * panel's plate thickness and stated bevels for HEXAGONAL sections, a biconvex arc at the
	 * mean thickness ratio t / MAC for AIRFOIL and ROUNDED. For HEXAGONAL fins the leading- and
	 * trailing-edge wedges' shares keep the nonlinear bounds of {@link #simpleSweepWaveDragPlanformCD}.
	 * Otherwise the simple-sweep estimate is used.
	 *
	 * @param mach freestream Mach number
	 * @return wave drag coefficient referenced to the fin planform area
	 */
	double waveDragPlanformCD(double mach) {
		if (!AblationConfig.finWaveDragAreaRule) {
			return simpleSweepWaveDragPlanformCD(mach);
		}
		if (AblationConfig.disableDatcomFinWaveDrag) {
			return 0.0;
		}
		if (mach <= 1.0001 || macLength <= MathUtil.EPSILON || thickness <= 0 || cosGammaLead < 1e-6) {
			return 0.0;
		}
		FinThicknessWaveDrag areaRule = thicknessWaveDrag();
		if (areaRule == null) {
			return simpleSweepWaveDragPlanformCD(mach);
		}
		double beta = Math.sqrt(mach * mach - 1.0);
		switch (crossSection) {
			case AIRFOIL:
			case ROUNDED:
				return areaRule.planformCD(beta);
			case HEXAGONAL: {
				double tau = thickness / macLength;
				double leadingEdge = hexagonalWedgeLeadingEdgeCD(mach);
				double trailingEdge = hexagonalTrailingBevelLength() > MathUtil.EPSILON
						? Math.min(Math.max(areaRule.trailingPlanformCD(beta), 0.0) / tau,
								BarrowmanDragCalculator.calculateBaseCD(mach))
						: 0.0;
				return tau * (leadingEdge + trailingEdge);
			}
			default:
				return 0.0;
		}
	}

	/**
	 * The area-rule wave drag of this panel ({@link FinThicknessWaveDrag}), built on first use and
	 * shared between calculators of the same geometry; null when the outline is degenerate.
	 */
	private FinThicknessWaveDrag thicknessWaveDrag() {
		FinThicknessWaveDrag t = thicknessWaveDrag;
		if ((t != null && t.attachmentBand() == AblationConfig.finWaveDragAttachmentBand) || planformStations == null) {
			return t;
		}
		synchronized (this) {
			if (thicknessWaveDrag == null || thicknessWaveDrag.attachmentBand() != AblationConfig.finWaveDragAttachmentBand) {
				double[] y = planformStations[0];
				double[] lead = planformStations[1];
				double[] trail = planformStations[2];
				if (crossSection == FinSet.CrossSection.HEXAGONAL) {
					thicknessWaveDrag = FinThicknessWaveDrag.absoluteWedges(y, lead, trail, thickness,
							hexagonalBevelLength(), hexagonalTrailingBevelLength());
				} else {
					thicknessWaveDrag = FinThicknessWaveDrag.scaledSection(y, lead, trail, thickness / macLength,
							BICONVEX_FRACTION, BICONVEX_THICKNESS, BICONVEX_SECTION_FACTOR);
				}
			}
			return thicknessWaveDrag;
		}
	}

	/**
	 * Simple-sweep estimate of the supersonic thickness wave drag of the fin, referenced to its
	 * planform area (USAF DATCOM Section 4.1.5.1 as formerly applied here; used when
	 * {@link AblationConfig#finWaveDragAreaRule} is off, and for the section scaling of the
	 * transonic law).
	 * <p>
	 * C_Dw = K (t/c)^2 g(m) / beta, with m = beta cot(Lambda_LE) and g from
	 * {@link #sweptWaveDragFactor}. K is the section factor: for a section with
	 * leading-edge wedge length x1, flat x2 and trailing-edge wedge length x3,
	 * K = c (1/x1 + 1/x3) (Ackeret; DATCOM's c(c - x2)/(x1 x3)), which is 4 for a
	 * symmetric double wedge and 16/3 for a biconvex section. A HEXAGONAL fin whose bevel
	 * length is known uses that length for x1 and, assuming a symmetric profile, for x3;
	 * otherwise it is taken as a double wedge (x1 = x3 = c/2).
	 * <p>
	 * For HEXAGONAL fins the drag is split into its leading- and trailing-edge wedge parts,
	 * each a frontal (span x thickness) coefficient (t/x) g / beta:
	 * <ul>
	 * <li>the leading-edge part is bounded by the square-edge stagnation value
	 * Cp_stag cos^2(Lambda_LE); when the shock detaches it is kept, and
	 * {@link #hexagonalLeadingEdgeCD} adds any excess blunt-edge drag;</li>
	 * <li>the trailing-edge part is bounded by the blunt-base value, since a chamfered
	 * trailing edge cannot draw more suction than a square one of the same thickness.</li>
	 * </ul>
	 * Linear theory, valid for thin wedges, would otherwise grow without bound for a steep
	 * chamfer on plate stock.
	 *
	 * @param mach freestream Mach number
	 * @return wave drag coefficient referenced to the fin planform area
	 */
	double simpleSweepWaveDragPlanformCD(double mach) {
		// Model-sensitivity knob (AblationConfig); off in production, and setting it raises
		// Warning.ABLATION_ACTIVE. It zeroes the fin wave drag.
		if (info.openrocket.core.aerodynamics.AblationConfig.disableDatcomFinWaveDrag) {
			return 0.0;
		}
		if (mach <= 1.0001 || macLength <= MathUtil.EPSILON || thickness <= 0 || cosGammaLead < 1e-6) {
			return 0.0;
		}

		double tau = thickness / macLength;
		double beta = Math.sqrt(mach * mach - 1.0);
		double phi = sweptWaveDragFactor(beta, Math.min(1.0, cosGammaLead)) / beta;

		switch (crossSection) {
			case AIRFOIL:
			case ROUNDED:
				// Biconvex approximation: K = 16/3
				return 16.0 / 3.0 * tau * tau * phi;
			case HEXAGONAL: {
				double x3 = hexagonalTrailingBevelLength();
				double leadingEdge = hexagonalWedgeLeadingEdgeCD(mach, phi);
				// x3 = 0: no trailing wedge (blunt-base or single-wedge section); the blunt
				// trailing edge is charged as base drag (calculateComponentBaseCD).
				double trailingEdge = x3 > MathUtil.EPSILON
						? Math.min(thickness / x3 * phi, BarrowmanDragCalculator.calculateBaseCD(mach))
						: 0.0;
				return tau * (leadingEdge + trailingEdge);
			}
			default:
				return 0.0;
		}
	}

	/**
	 * Leading-edge wedge length x1 of a HEXAGONAL section: the known bevel, else a double wedge
	 * (c/2). With an unknown trailing bevel the section is taken as symmetric, so x1 is at most
	 * c/2; a stated trailing bevel lets x1 run up to the chord (asymmetric double wedges,
	 * single wedges).
	 */
	private double hexagonalBevelLength() {
		if (Double.isNaN(leadingEdgeBevelLength) || leadingEdgeBevelLength <= MathUtil.EPSILON) {
			return 0.5 * macLength;
		}
		return Math.min(leadingEdgeBevelLength, Double.isNaN(trailingEdgeBevelLength) ? 0.5 * macLength : macLength);
	}

	/**
	 * Trailing-edge wedge length x3 of a HEXAGONAL section: the stated trailing bevel (0 for no
	 * trailing wedge), else symmetric with the leading edge. Linear theory (Ackeret; DATCOM
	 * 4.1.5.1) charges each wedge (t/2)^2 / x per surface, so K = c (1/x1 + 1/x3).
	 */
	private double hexagonalTrailingBevelLength() {
		if (Double.isNaN(trailingEdgeBevelLength)) {
			return hexagonalBevelLength();
		}
		return Math.min(Math.max(trailingEdgeBevelLength, 0.0), macLength);
	}

	/** An AIRFOIL section with a stated leading-edge radius is a sharp-nosed biconvex. */
	private boolean isSharpBiconvex() {
		return crossSection == FinSet.CrossSection.AIRFOIL && !Double.isNaN(leadingEdgeRadius);
	}

	/** Leading-edge-normal Mach below which a faired round edge carries no pressure drag. */
	private static final double LE_RADIUS_MACH_ONSET = 0.8;

	/**
	 * Pressure drag of a stated leading-edge radius on a HEXAGONAL or biconvex section, in the
	 * frame of the other leading-edge terms (frontal span x thickness coefficient, before the
	 * caller's cos^2(Lambda_LE) sweep factor).
	 * <p>
	 * The rounded edge is a half cylinder of radius r faired into the section. By the
	 * independence principle for swept cylinders (R.T. Jones, NACA Report 863) it sees the
	 * normal Mach number M_n = M cos(Lambda) and the normal dynamic pressure q cos^2(Lambda),
	 * which gives D / q = C_d,n (2 r) s cos^2(Lambda). Modified Newtonian theory (Lees 1955;
	 * Anderson, Hypersonic and High-Temperature Gas Dynamics, Sec. 3.3) gives the front half
	 * cylinder C_d,n = (2/3) Cp_max(M_n), Cp_max being the Rayleigh pitot stagnation coefficient.
	 * Below M_n = 1 a faired edge recovers its suction; the term is blended in with a
	 * smoothstep from M_n = 0.8 (the transonic drag-rise window of the other fin wave-drag
	 * blends) and is exactly zero below it, so subsonic flight is untouched.
	 * <p>
	 * Only the stated radius counts: an unknown radius (NaN) adds nothing, so rockets that do
	 * not supply it are unchanged.
	 */
	private double leadingEdgeRadiusCD(double mach) {
		if (Double.isNaN(leadingEdgeRadius) || leadingEdgeRadius <= 0 || thickness <= MathUtil.EPSILON
				|| (crossSection != FinSet.CrossSection.HEXAGONAL && !isSharpBiconvex())) {
			return 0.0;
		}
		return roundNoseCD(mach, 2 * Math.min(leadingEdgeRadius, thickness / 2) / thickness);
	}

	/**
	 * Modified-Newtonian pressure drag of a round leading edge of diameter {@code diameterRatio} x t,
	 * in the frame of the other leading-edge terms (frontal span x thickness coefficient, before the
	 * caller's cos^2(Lambda_LE) sweep factor); see {@link #leadingEdgeRadiusCD} for the law. Zero at
	 * and below an edge-normal Mach number of 0.8.
	 */
	private double roundNoseCD(double mach, double diameterRatio) {
		double machNormal = mach * cosGammaLead;
		if (machNormal <= LE_RADIUS_MACH_ONSET || !(diameterRatio > 0)) {
			return 0.0;
		}
		double ramp = smoothstep((machNormal - LE_RADIUS_MACH_ONSET) / (1.0 - LE_RADIUS_MACH_ONSET));
		// calculateStagnationCD is 0.85 Cp_max (a flat face); the Newtonian cylinder needs Cp_max.
		double cpMax = BarrowmanDragCalculator.calculateStagnationCD(Math.max(machNormal, 1.0)) / 0.85;
		return ramp * (2.0 / 3.0) * cpMax * diameterRatio;
	}

	/**
	 * Upstream OpenRocket's round-leading-edge pressure drag: a circular cylinder of diameter t in
	 * cross flow with no base drag, Barrowman's empirical formula (Niskanen, Development of an Open
	 * Source Model Rocket Simulation Software, 2009, Eq. 3.89; Barrowman's thesis pp. 48-57), as a
	 * frontal (span x thickness) coefficient. Kept for ROUNDED
	 * fins, a plate whose edges are full half-cylinders (radius t/2): Holder and Chinneck's
	 * semicircular plate edge (Aeronautical Quarterly 1954, in Hoerner p. 16-17 Fig. 22, x/t = 0.5) has
	 * C_D = 0.95 at M 1.4 and 1.09 at M 1.8 on the edge's frontal area, against 0.99 and 1.07 here.
	 */
	private static double roundEdgeCylinderCD(double mach) {
		if (mach < 0.9) {
			return Math.pow(1 - pow2(mach), -0.417) - 1;
		} else if (mach < 1) {
			return 1 - 1.785 * (mach - 0.9);
		} else {
			return 1.214 - 0.502 / pow2(mach) + 0.1095 / pow2(pow2(mach));
		}
	}

	/**
	 * Leading-edge pressure drag of a round-nosed AIRFOIL section whose radius is not stated, as a
	 * frontal (span x thickness) coefficient before the caller's cos^2(Lambda_LE) factor.
	 * <p>
	 * Up to M 0.8 this is upstream's {@link #roundEdgeCylinderCD}, the subsonic regime this code keeps
	 * as upstream's. That formula is the drag of a round edge whose diameter is the whole thickness,
	 * right for ROUNDED, but an airfoil's nose is far smaller: the NACA four-digit sections have
	 * r = 1.1019 (t/c)^2 c (Abbott and von Doenhoff, Sec. 6.4), 0.89 % of the chord for a 9 % section
	 * against t/2 = 4.5 %. Above M 0.8 ({@link AblationConfig#airfoilNoseRadius}) the nose is the
	 * modified-Newtonian half cylinder of that radius ({@link #roundNoseCD}, the law used for a stated
	 * radius), and the rest of the section carries the biconvex thickness wave drag below. Upstream's
	 * term is faded out with a smoothstep from M 0.8 to M 1.0 (a continuity device, not physics; the
	 * nose term ramps in over the same window of the edge-normal Mach number).
	 * <p>
	 * Data: Rainey (NACA RM L9L16, Fig. 12) measured the two-dimensional pressure drag of an NACA
	 * 65-009 section, c_dp = 0.0476, 0.0430, 0.0416 at M 1.62, 1.93, 2.40. This law gives a 9 % section
	 * 0.0529, 0.0460, 0.0403; upstream's gives 0.128, 0.124, 0.122. With the 65-009's own, smaller radius
	 * (0.51 % c) the same law is 6-25 % low: the region just behind the nose, whose surface slopes are
	 * too steep for linear theory, carries more compression than the biconvex arc gives it.
	 * <p>
	 * The switch is off in production; see {@link AblationConfig#DEFAULT_AIRFOIL_NOSE_RADIUS}.
	 */
	private double airfoilLeadingEdgeCD(double mach) {
		double cylinder = roundEdgeCylinderCD(mach);
		if (!AblationConfig.airfoilNoseRadius || mach <= SUBSONIC_PARITY_MACH) {
			return cylinder;
		}
		double fade = smoothstep((mach - SUBSONIC_PARITY_MACH) / (1.0 - SUBSONIC_PARITY_MACH));
		return (1 - fade) * cylinder + roundNoseCD(mach, airfoilNoseDiameterRatio);
	}

	/**
	 * Linear-theory leading-edge wedge wave drag of a HEXAGONAL fin, as a frontal
	 * (span x thickness) coefficient (t/x1) g / beta, bounded by the square-edge stagnation
	 * value Cp_stag cos^2(Lambda_LE).
	 */
	private double hexagonalWedgeLeadingEdgeCD(double mach, double phi) {
		return Math.min(thickness / hexagonalBevelLength() * phi, leadingEdgeStagnationCapCD(mach));
	}

	/**
	 * Upper bound of a HEXAGONAL fin's leading-edge wedge drag as a frontal (span x thickness)
	 * coefficient: the square-edge stagnation value Cp_stag cos^2(Lambda_LE), the drag of a flat face
	 * of the plate's thickness.
	 * <p>
	 * By the independence principle (R.T. Jones, NACA Report 863) a swept edge sees the normal
	 * component of the flow alone, at the edge-normal Mach number M_n = M cos(Lambda_LE) and the
	 * dynamic pressure q cos^2(Lambda_LE); for inviscid flow past an infinite swept edge this is exact,
	 * a Galilean change of frame along the edge, and it is the basis of the yawed-cylinder analyses
	 * (Reshotko and Beckwith, NACA Report 1379) and of the cross-flow drag of inclined bodies at the
	 * cross-flow Mach number (Allen and Perkins, NACA Report 1048; Gowen and Perkins, NACA RM A52C20).
	 * Hoerner (Fluid-Dynamic Drag, p. 18-16) finds the measured edge pressure of 60 and 70 deg swept
	 * delta wings at M 5-7 within 10 % of the stagnation pressure times cos^2(Lambda). A face of a
	 * swept edge can therefore not exceed Cp_stag(M_n) cos^2(Lambda_LE), the bound the leading-edge radius and
	 * detached-shock terms of this class already use. Cp_stag is 0.85 Cp_max (Hoerner's flat-face
	 * ratio, as in {@link BarrowmanDragCalculator#calculateStagnationCD}), here with the exact Cp_max
	 * ({@link #stagnationPressureCoefficient}), continuous at M_n = 1 where the edge goes sonic in flight.
	 * With {@link AblationConfig#finLeadingEdgeCapNormalMach} off, Cp_stag is taken at the freestream Mach
	 * number, as formerly (19 % higher at M 2 on a 53.6 deg edge).
	 */
	private double leadingEdgeStagnationCapCD(double mach) {
		if (!AblationConfig.finLeadingEdgeCapNormalMach) {
			return BarrowmanDragCalculator.calculateStagnationCD(mach) * pow2(cosGammaLead);
		}
		return 0.85 * stagnationPressureCoefficient(mach * cosGammaLead) * pow2(cosGammaLead);
	}

	/**
	 * Stagnation pressure coefficient Cp_max = (p_0 - p) / q, gamma 1.4: isentropic below M = 1, the
	 * Rayleigh pitot formula above (NACA Report 1135).
	 */
	static double stagnationPressureCoefficient(double mach) {
		double g = 1.4;
		double m2 = mach * mach;
		if (!(m2 > 0)) {
			return 1.0;
		}
		double ratio;
		if (mach <= 1) {
			ratio = Math.pow(1 + 0.5 * (g - 1) * m2, g / (g - 1));
		} else {
			ratio = Math.pow((g + 1) * (g + 1) * m2 / (4 * g * m2 - 2 * (g - 1)), g / (g - 1))
					* (1 - g + 2 * g * m2) / (g + 1);
		}
		return (ratio - 1) / (0.5 * g * m2);
	}

	/**
	 * Leading-edge wedge wave drag of a HEXAGONAL fin as counted in the wave drag, a frontal
	 * (span x thickness) coefficient bounded by the square-edge stagnation value: the leading
	 * wedge's share of the area-rule drag ({@link AblationConfig#finWaveDragAreaRule}), else
	 * {@link #hexagonalWedgeLeadingEdgeCD(double, double)}.
	 */
	private double hexagonalWedgeLeadingEdgeCD(double mach) {
		if (info.openrocket.core.aerodynamics.AblationConfig.disableDatcomFinWaveDrag
				|| mach <= 1.0001 || macLength <= MathUtil.EPSILON || thickness <= 0 || cosGammaLead < 1e-6) {
			return 0.0;
		}
		double beta = Math.sqrt(mach * mach - 1.0);
		FinThicknessWaveDrag areaRule = AblationConfig.finWaveDragAreaRule ? thicknessWaveDrag() : null;
		if (areaRule != null) {
			double tau = thickness / macLength;
			double leadingEdge = Math.max(areaRule.leadingPlanformCD(beta), 0.0) / tau;
			if (AblationConfig.subsonicEdgeWedgeFaceDrag) {
				leadingEdge += subsonicEdgeWedgeFaceCD(mach, areaRule.leadingAveragingLiftPlanformCD(beta) / tau);
			}
			return Math.min(leadingEdge, leadingEdgeStagnationCapCD(mach));
		}
		return hexagonalWedgeLeadingEdgeCD(mach, sweptWaveDragFactor(beta, Math.min(1.0, cosGammaLead)) / beta);
	}

	/**
	 * Pressure drag of the face of a HEXAGONAL fin's leading-edge wedge behind a subsonic leading
	 * edge, as a frontal (span x thickness) coefficient in the frame of
	 * {@link #hexagonalWedgeLeadingEdgeCD(double)} ({@link AblationConfig#subsonicEdgeWedgeFaceDrag}).
	 * <p>
	 * Behind a subsonic leading edge, M_n = M cos(Lambda_LE) &lt; 1, linear theory gives a swept wedge
	 * almost no drag: in the edge-normal plane the compression of the wedge face is returned by the
	 * suction round the convex corner where the wedge meets the flat or the ridge, and an infinite
	 * swept wing with subsonic edges has no wave drag at all. The flow cannot follow a corner that
	 * turns it by theta_n = atan(tan(theta) / cos(Lambda_LE)) of 20-60 deg (a plate bevel in the
	 * normal plane); it separates there, the face keeps its high pressure and the suction is lost.
	 * By the independence principle (R.T. Jones, NACA Report 863) the face then carries the
	 * modified-Newtonian pressure of the normal flow, Cp_max(M_n) sin^2(theta_n), on the normal
	 * dynamic pressure q cos^2(Lambda_LE): a frontal coefficient Cp_max(M_n) sin^2(theta_n)
	 * cos^2(Lambda_LE), with Cp_max the stagnation pressure coefficient (isentropic below M_n = 1;
	 * Lees' modified Newtonian law, as in {@link #leadingEdgeRadiusCD} and, above M_n = 1, the
	 * detached-shock branch {@link #hexagonalLeadingEdgeCD}).
	 * <p>
	 * Measured: NACA Report 1238 (Love 1955; eleven 8 % double-wedge delta wings, ridge at 18 % chord,
	 * M 1.62-2.40) and NACA RM L55D13 (Henderson 1955; seven 6 % rhombic delta wings). Where M_n &lt; 0.7
	 * the measured wave drag exceeds the averaged linear theory by about this face drag (wings with
	 * theta_n of 30-52 deg are 25-45 % low without it); where M_n is 0.7-1 the averaged theory alone
	 * already meets or exceeds the data. There the area rule's edge-sonic averaging carries the same
	 * nonlinear edge drag as the edge approaches its sonic condition, so the face term is reduced by
	 * the largest lift that averaging has given the leading share at this or any lower Mach number
	 * ({@link FinThicknessWaveDrag#leadingAveragingLiftPlanformCD}) and vanishes once that lift reaches
	 * it. A smoothstep over M_n from 2 - {@link #HEX_LE_MACH_FULL} to 1, the mirror of the
	 * detached-shock branch's ramp, keeps the drag continuous at M_n = 1 should that hand-over not be
	 * complete there; like that ramp it is a continuity device, not physics.
	 *
	 * @param mach          freestream Mach number
	 * @param averagingLift the averaging's lift of the leading share, on the same frontal basis
	 * @return frontal face-drag coefficient, before the caller's thickness-ratio scaling
	 */
	private double subsonicEdgeWedgeFaceCD(double mach, double averagingLift) {
		if (!(thickness > 0)) {
			return 0.0;
		}
		return subsonicEdgeWedgeFaceCD(mach, cosGammaLead, (thickness / 2.0) / hexagonalBevelLength(), averagingLift);
	}

	/**
	 * The face drag of {@link #subsonicEdgeWedgeFaceCD(double, double)} for a leading-edge wedge of
	 * streamwise half-angle atan(tanTheta) on an edge of sweep acos(cosLE).
	 *
	 * @param mach          freestream Mach number
	 * @param cosLE         cosine of the leading-edge sweep
	 * @param tanTheta      tangent of the wedge's streamwise half-angle, (t / 2) / x1
	 * @param averagingLift the area-rule averaging's lift of the leading share, frontal basis
	 * @return frontal (span x thickness) face-drag coefficient
	 */
	public static double subsonicEdgeWedgeFaceCD(double mach, double cosLE, double tanTheta, double averagingLift) {
		double machNormal = mach * cosLE;
		if (machNormal >= 1.0 || !(cosLE > 0) || !(tanTheta > 0)) {
			return 0.0;
		}
		double onset = 2.0 - HEX_LE_MACH_FULL;
		double fade = 1.0 - smoothstep((machNormal - onset) / (1.0 - onset));
		double tanNormal = tanTheta / cosLE;
		double sin2Normal = tanNormal * tanNormal / (1.0 + tanNormal * tanNormal);
		// calculateStagnationCD is 0.85 Cp_max (a flat face's mean); the Newtonian face needs Cp_max
		double cpMax = BarrowmanDragCalculator.calculateStagnationCD(machNormal) / 0.85;
		return fade * Math.max(0.0, cpMax * sin2Normal * cosLE * cosLE - averagingLift);
	}

	/**
	 * Sweep factor g(m) of the linear-theory thickness wave drag, C_Dw = K (t/c)^2 g / beta,
	 * with m = beta cot(Lambda_LE).
	 * <ul>
	 * <li>Subsonic leading edge (m &lt;= 1): g = m, i.e. C_Dw = K (t/c)^2 cot(Lambda_LE)
	 * (DATCOM Eq. 4.1.5.1-l).</li>
	 * <li>Supersonic leading edge (m &gt;= 1.5): simple-sweep theory (R.T. Jones, NACA
	 * Report 863) applied to the section normal to the leading edge, M_n = M cos(Lambda),
	 * (t/c)_n = (t/c)/cos(Lambda), gives C_Dw = K (t/c)^2 / sqrt(M^2 - sec^2(Lambda)), that is
	 * g = m / sqrt(m^2 - 1). It reduces to Ackeret, g = 1, for an unswept fin.</li>
	 * <li>In between, a cubic Hermite matching value and slope at both ends. Infinite-span
	 * theory is singular at the sonic leading edge, while the finite-wing drag stays finite
	 * with a peak just above it; the bridge stands in for that peak.</li>
	 * </ul>
	 *
	 * @param beta  sqrt(M^2 - 1)
	 * @param cosLE cosine of the leading-edge sweep angle
	 * @return g(m)
	 */
	static double sweptWaveDragFactor(double beta, double cosLE) {
		double sinLE = Math.sqrt(Math.max(0.0, 1.0 - cosLE * cosLE));
		if (sinLE < 1e-9) {
			return 1.0;
		}
		double m = beta * cosLE / sinLE;
		if (m <= 1.0) {
			return m;
		}
		double mHigh = WAVE_SONIC_LE_HIGH;
		if (m >= mHigh) {
			return m / Math.sqrt(m * m - 1.0);
		}
		double gHigh = mHigh / Math.sqrt(mHigh * mHigh - 1.0);
		double dgHigh = -1.0 / Math.pow(mHigh * mHigh - 1.0, 1.5);
		double dm = mHigh - 1.0;
		double t = (m - 1.0) / dm;
		double t2 = t * t;
		double t3 = t2 * t;
		return (2 * t3 - 3 * t2 + 1) * 1.0
				+ (t3 - 2 * t2 + t) * dm * 1.0
				+ (-2 * t3 + 3 * t2) * gHigh
				+ (t3 - t2) * dm * dgHigh;
	}

	@Override
	public double calculateComponentBaseCD(FlightConditions conditions,
			double baseCD, WarningSet warnings) {
		// a fin with 0 area contributes no drag
		if (finArea < MathUtil.EPSILON) {
			return 0.0;
		}

		// Trailing-edge base drag of a single fin: the base pressure coefficient acting on
		// the blunt part of the trailing edge. The caller multiplies by the fin count.
		return baseCD * span * trailingEdgeBaseThickness() / conditions.getRefArea();
	}

	/**
	 * Trailing-edge base drag of a single fin as a two-dimensional base
	 * ({@link TwoDimensionalBaseDrag}), on the blunt trailing-edge area of
	 * {@link #trailingEdgeBaseThickness()}.
	 * <p>
	 * The boundary-layer inputs are those of the fin itself: Hoerner's C_fB is the fin's own
	 * skin friction (form factor included) on the base area span x h, without the fin-body
	 * junction term, which is an interference drag of the body wall and not part of the
	 * boundary layer reaching the trailing edge; Chapman's X = c / (h Re_c^(1/5)) uses the mean
	 * aerodynamic chord. h is the physical trailing-edge thickness, so a ROUNDED edge, charged
	 * on half its thickness, keeps the boundary layer of its full thickness.
	 * <p>
	 * {@link AblationConfig#twoDimensionalFinBaseDrag} off restores the earlier charge, the
	 * axisymmetric base coefficient times the same area.
	 */
	@Override
	public double calculateComponentBaseCD(FlightConditions conditions, double baseCD, double frictionCD,
			WarningSet warnings) {
		if (!AblationConfig.twoDimensionalFinBaseDrag) {
			return calculateComponentBaseCD(conditions, baseCD, warnings);
		}
		double baseThickness = trailingEdgeBaseThickness();
		if (finArea < MathUtil.EPSILON || baseThickness <= MathUtil.EPSILON || span <= MathUtil.EPSILON) {
			return 0.0;
		}
		double sRef = conditions.getRefArea();
		double h = isRoundedWithoutStatedEdge() ? thickness : baseThickness;
		double cfB = (frictionCD * sRef - junctionDragArea(thickness, rootChord)) / (span * h);
		double cdb = TwoDimensionalBaseDrag.baseDragCoefficient(conditions.getMach(), cfB,
				chapmanBoundaryLayerParameter(conditions, h));
		return cdb * span * baseThickness / sRef;
	}

	/** A ROUNDED fin whose trailing-edge thickness is implied by the section, not stated. */
	private boolean isRoundedWithoutStatedEdge() {
		return crossSection == FinSet.CrossSection.ROUNDED && Double.isNaN(trailingEdgeThickness);
	}

	/**
	 * Chapman's c / (h Re_c^(1/5)) (NACA Report 1109, Fig. 8), proportional to the ratio of
	 * turbulent boundary-layer thickness to base height; NaN when the flow is at rest.
	 */
	private double chapmanBoundaryLayerParameter(FlightConditions conditions, double h) {
		double nu = conditions.getAtmosphericConditions().getKinematicViscosity();
		double re = conditions.getVelocity() * macLength / nu;
		if (!(re > 1.0) || macLength <= MathUtil.EPSILON) {
			return Double.NaN;
		}
		return macLength / (h * Math.pow(re, 0.2));
	}

	/**
	 * Blunt trailing-edge thickness on which base pressure acts. An explicitly specified
	 * trailing-edge thickness ({@link FinSet#getTrailingEdgeThickness()}) wins; otherwise
	 * the cross-section implies it, as in Barrowman/OpenRocket: SQUARE has a fully blunt
	 * trailing edge, ROUNDED is charged half of that, and AIRFOIL and HEXAGONAL are sharp.
	 * <p>
	 * The half charge for ROUNDED is kept because the available data bracket it without fixing
	 * it: rounding the cut-off ends of two fuselages kept 75-80% of the blunt-end base drag
	 * (Hoerner, "Fluid-Dynamic Drag", 1965, Fig. 13-10: Arado body 0.03 vs 0.04, He-177 0.012 vs
	 * 0.015), but at forebody drag coefficients C_fB of order 0.5, where Hoerner (p. 3-20) expects
	 * rounding to be "hardly noticeable"; fins have C_fB of 0.1-0.3, where a round edge pulls the
	 * flow further into the base, and a section faired all the way into a round trailing edge (the
	 * reversed NACA 0012 of Fig. 6-28) keeps only about an eighth of the wedge's base drag.
	 */
	private double trailingEdgeBaseThickness() {
		if (!Double.isNaN(trailingEdgeThickness)) {
			return Math.min(trailingEdgeThickness, thickness);
		}
		switch (crossSection) {
			case SQUARE:
				return thickness;
			case ROUNDED:
				return thickness / 2;
			default:
				return 0.0;
		}
	}

	private void calculateInterferenceFinCount(FinSet component) {
		RocketComponent parent = component.getParent();
		if (parent == null) {
			throw new IllegalStateException("fin set without parent component");
		}

		double lead = component.toRelative(Coordinate.NUL, parent)[0].getX();
		double trail = component.toRelative(new Coordinate(component.getLength()),
				parent)[0].getX();

		/*
		 * The counting fails if the fin root chord is very small, in that case assume
		 * no other fin interference than this fin set.
		 */
		if (trail - lead < 0.007) {
			interferenceFinCount = finCount;
		} else {
			interferenceFinCount = 0;
			for (RocketComponent c : parent.getChildren()) {
				if (c instanceof FinSet) {
					double finLead = c.toRelative(Coordinate.NUL, parent)[0].getX();
					double finTrail = c.toRelative(new Coordinate(c.getLength()), parent)[0].getX();

					// Compute overlap of the fins

					if ((finLead < trail - 0.005) && (finTrail > lead + 0.005)) {
						interferenceFinCount += ((FinSet) c).getFinCount();
					}
				}
			}
		}
		if (interferenceFinCount < component.getFinCount()) {
			throw new BugException("Counted " + interferenceFinCount + " parallel fins, " +
					"when component itself has " + component.getFinCount() +
					", fin points=" + Arrays.toString(component.getFinPoints()));
		}
	}

}
