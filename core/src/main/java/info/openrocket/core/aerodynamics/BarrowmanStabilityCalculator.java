package info.openrocket.core.aerodynamics;

import static info.openrocket.core.util.MathUtil.pow2;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.IdentityHashMap;
import java.util.LinkedHashMap;
import java.util.LinkedList;
import java.util.List;
import java.util.Map;
import java.util.Queue;

import info.openrocket.core.aerodynamics.barrowman.FinSetCalc;
import info.openrocket.core.masscalc.MassCalculator;
import info.openrocket.core.aerodynamics.barrowman.RocketComponentCalc;
import info.openrocket.core.aerodynamics.barrowman.SupersonicFinDamping;
import info.openrocket.core.aerodynamics.barrowman.SymmetricComponentCalc;
import info.openrocket.core.logging.Warning;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.ComponentAssembly;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.InstanceContext;
import info.openrocket.core.rocketcomponent.InstanceMap;
import info.openrocket.core.rocketcomponent.ParallelStage;
import info.openrocket.core.rocketcomponent.PodSet;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.SymmetricComponent;
import info.openrocket.core.unit.UnitGroup;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.CoordinateIF;
import info.openrocket.core.util.MathUtil;
import info.openrocket.core.util.ModID;
import info.openrocket.core.util.Reflection;

/**
 * Stability portion of the extended Barrowman aerodynamic calculator.
 */
public class BarrowmanStabilityCalculator implements StabilityCalculator {

	private static final double STALL_ANGLE = 17.5 * Math.PI / 180;
	private static final String BARROWMAN_PACKAGE = "info.openrocket.core.aerodynamics.barrowman";
	private static final String BARROWMAN_SUFFIX = "Calc";

	/**
	 * Multiplier on the quadratic pitch/yaw damping heuristic of
	 * {@link #getDampingMultiplier}, the fallback used only where no damping derivative is
	 * defined. Upstream OpenRocket applies the same factor of 3 ("Higher damping yields much
	 * more realistic apogee turn"); it is not a fork tuning.
	 */
	static final double DAMPING_MULTIPLIER = 3.0;

	/**
	 * Cm_alpha-dot as a fraction of Cmq. Heuristic: free-flight range data only
	 * resolves the sum (Cmq + Cm_alpha-dot), and this ratio is not separately validated.
	 */
	static final double CM_ALPHA_DOT_OVER_CMQ = 0.4;

	/**
	 * Body fraction of the total CNa used by the Magnus heuristic in
	 * {@link #calculateDampingMoments}.
	 */
	private static final double MAGNUS_BODY_CNA_FRACTION = 0.3;

	/** Body length behind the nose counted as forebody, in reference diameters. */
	private static final double FOREBODY_BODY_CALIBERS = 2.0;

	private final WarningSet ignoreWarningSet = new WarningSet();

	private Map<RocketComponent, RocketComponentCalc> calcMap = null;
	private double cacheDiameter = -1;
	private double cacheLength = -1;

	/** Current shock geometry for the calculation pass (Phase 3b). */
	private ShockGeometry shockGeometry = null;

	/*
	 * Component forces of the last completed calculateNonAxialForces call, and the inputs they
	 * were computed from. A simulation step evaluates the aerodynamics and then, for the data
	 * store, asks for the component breakdown at the very same flight conditions (the same
	 * FlightConditions object, unmodified) to record the damping moment; that breakdown takes
	 * copies of these forces instead of evaluating every component again
	 * (getForceAnalysisReusingLast). Each component's forces are a function of the flight
	 * conditions, the shock geometry, the component's instances and its calculator, all of
	 * which the key pins: the conditions object and its modification ID, the configuration, its
	 * and the rocket's modification IDs, the active stages, the calculator map, and a shock
	 * geometry describing the same flow (ShockGeometry.sameFlow).
	 */
	private final Map<RocketComponent, AerodynamicForces> lastForces = new IdentityHashMap<>();
	private FlightConditions lastConditions = null;
	private ModID lastConditionsModID = null;
	private FlightConfiguration lastConfiguration = null;
	private ModID lastConfigurationModID = null;
	private ModID lastRocketModID = null;
	private long lastStageMask = 0;
	private ShockGeometry lastShockGeometry = null;
	private Map<RocketComponent, RocketComponentCalc> lastCalcMap = null;
	/** Set while getForceAnalysisReusingLast reuses the last component forces. */
	private boolean reuseLastForces = false;

	@Override
	public StabilityCalculator newInstance() {
		return new BarrowmanStabilityCalculator();
	}

	@Override
	public double getStallAngle() {
		return STALL_ANGLE;
	}

	@Override
	public CoordinateIF getCP(FlightConfiguration configuration, FlightConditions conditions, WarningSet warnings) {
		return calculateNonAxialForces(configuration, conditions, warnings).getCP();
	}

	@Override
	public AerodynamicForces calculateNonAxialForces(FlightConfiguration configuration,
			FlightConditions conditions, WarningSet warnings) {
		ensureCalcMap(configuration);

		WarningSet actualWarnings = (warnings != null) ? warnings : ignoreWarningSet;

		lastConditions = null;
		lastForces.clear();
		bodyLiftSlope.clear();

		InstanceMap imap = configuration.getActiveInstances();
		AerodynamicForces assemblyForces = new AerodynamicForces().zero();
		Map<RocketComponent, AerodynamicForces> symmetricForces = new IdentityHashMap<>();
		double cmq = 0;
		double cmAlphaDot = 0;

		for (Map.Entry<RocketComponent, ArrayList<InstanceContext>> entry : imap.entrySet()) {
			RocketComponent comp = entry.getKey();
			List<InstanceContext> contextList = entry.getValue();

			RocketComponentCalc calcObj = calcMap.get(comp);
			if (calcObj == null) {
				continue;
			}

			// Pass shock geometry to component calc (Phase 3b)
			calcObj.setShockGeometry(shockGeometry);

			AerodynamicForces componentForces = calculateComponentNonAxialForces(conditions, comp, calcObj,
					contextList, actualWarnings);
			lastForces.put(comp, componentForces);
			assemblyForces.merge(componentForces);
			cmq += componentForces.getCmq();
			cmAlphaDot += componentForces.getCmAlphaDot();
			if (comp instanceof SymmetricComponent) {
				symmetricForces.put(comp, componentForces);
			}
		}

		// Pitch damping derivatives from the per-component lift already computed above,
		// so that they cost nothing extra per aerodynamic evaluation. Subsonically the
		// strip-theory sum with the heuristic Cm_alpha-dot = 0.4 Cmq; above M 1.1 supersonic
		// linear theory (fins) and slender-body apparent mass (bodies), blended over M 0.8-1.1
		// (calculateComponentNonAxialForces). The former 3.5x Gaussian augmentation at M 1
		// (unsourced) put the Basic Finner Cmq at 4-6x the ADA636861 range data at M 1.05-1.12.
		assemblyForces.setCmq(cmq);
		assemblyForces.setCmAlphaDot(linearTheoryDampingWeight(conditions.getMach()) > 0 ? cmAlphaDot
				: CM_ALPHA_DOT_OVER_CMQ * cmq);

		setForebodyNormalForce(configuration, conditions, symmetricForces, assemblyForces);

		lastConditions = conditions;
		lastConditionsModID = conditions.getModID();
		lastConfiguration = configuration;
		lastConfigurationModID = configuration.getModID();
		lastRocketModID = configuration.getRocket().getModID();
		lastStageMask = activeStageMask(configuration);
		lastShockGeometry = shockGeometry;
		lastCalcMap = calcMap;

		return assemblyForces;
	}

	/**
	 * {@link #getForceAnalysis} for a caller that discards the warnings, taking the component
	 * forces from the last {@link #calculateNonAxialForces} call when that call had exactly the
	 * same inputs (see {@link #lastForces}); the component forces are copies, so the caller may
	 * modify them. Otherwise the components are evaluated as by getForceAnalysis.
	 *
	 * @param configuration the configuration
	 * @param conditions    the flight conditions
	 * @param warnings      the set the evaluated components add their warnings to (they are
	 * 	discarded)
	 * @return the component and assembly forces
	 */
	public StabilityForceBreakdown getForceAnalysisReusingLast(FlightConfiguration configuration,
			FlightConditions conditions, WarningSet warnings) {
		ensureCalcMap(configuration);
		boolean reuse = conditions == lastConditions && conditions.getModID() == lastConditionsModID
				&& configuration == lastConfiguration && configuration.getModID() == lastConfigurationModID
				&& configuration.getRocket().getModID() == lastRocketModID
				&& activeStageMask(configuration) == lastStageMask && lastStageMask != -1L
				&& calcMap == lastCalcMap && ShockGeometry.sameFlow(shockGeometry, lastShockGeometry);
		reuseLastForces = reuse;
		try {
			return getForceAnalysis(configuration, conditions, warnings);
		} finally {
			reuseLastForces = false;
		}
	}

	/**
	 * @return whether a pitch damping derivative Cmq + Cm_alpha-dot can be applied: finite and
	 * 	strictly damping (negative)
	 */
	public static boolean isLinearDampingDefined(double dampingDerivative) {
		return Double.isFinite(dampingDerivative) && dampingDerivative < 0;
	}

	/**
	 * Record the normal force acting on the forebody -- the nose plus the first
	 * {@link #FOREBODY_BODY_CALIBERS} reference diameters of the body behind it -- and
	 * the axial position at which it acts. The asymmetric forebody vortex side force
	 * at high angle of attack scales with this load (Ericsson &amp; Reding, "Asymmetric
	 * Vortex Shedding from Bodies of Revolution", AIAA Progress in Astronautics and
	 * Aeronautics Vol. 104, 1986; Champigny, AGARD CP-536, 1994).
	 */
	private void setForebodyNormalForce(FlightConfiguration configuration, FlightConditions conditions,
			Map<RocketComponent, AerodynamicForces> symmetricForces, AerodynamicForces total) {
		SymmetricComponent nose = forebodyNose(configuration);
		if (nose == null) {
			total.setForebodyNormalForce(0, 0);
			return;
		}

		double noseStart = absoluteStartX(nose);
		double forebodyEnd = noseStart + nose.getLength() + FOREBODY_BODY_CALIBERS * conditions.getRefLength();
		double cn = 0;
		double moment = 0;
		for (SymmetricComponent comp = nose; comp != null; comp = comp.getNextSymmetricComponent()) {
			double start = absoluteStartX(comp);
			double length = comp.getLength();
			if (start >= forebodyEnd) {
				break;
			}
			AerodynamicForces forces = symmetricForces.get(comp);
			if (forces == null || !Double.isFinite(forces.getCN())) {
				continue;
			}
			double fraction = 1.0;
			double x;
			if (comp == nose || length <= 0) {
				CoordinateIF cp = forces.getCP();
				x = (cp.getWeight() != 0) ? cp.getX() : start + 0.5 * length;
			} else {
				// Body lift is spread along the segment: take the part inside the forebody
				fraction = MathUtil.clamp((forebodyEnd - start) / length, 0, 1);
				x = start + 0.5 * fraction * length;
			}
			cn += fraction * forces.getCN();
			moment += fraction * forces.getCN() * x;
		}
		double x = (Math.abs(cn) > MathUtil.EPSILON) ? moment / cn : noseStart + nose.getLength();
		total.setForebodyNormalForce(cn, x);
	}

	// Geometry of the forebody pass, which depends only on the component tree, the
	// components' properties and the active stages, but was recomputed (an active-component
	// walk and a transformation chain per component) at every evaluation.
	private FlightConfiguration forebodyConfig;
	private ModID forebodyRocketModID;
	private long forebodyActiveStages;
	private SymmetricComponent forebodyNose;
	/** toAbsolute(NUL)[0].getX() per component, filled as the pass reaches them */
	private final Map<SymmetricComponent, Double> forebodyStartX = new IdentityHashMap<>();

	/**
	 * The first active symmetric component without a predecessor (the nose), or null;
	 * recomputed when the configuration object, the rocket's modification ID or the active
	 * stages change, which also drops the cached component positions.
	 */
	private SymmetricComponent forebodyNose(FlightConfiguration configuration) {
		ModID rocketModID = configuration.getRocket().getModID();
		long activeStages = activeStageMask(configuration);
		if (configuration == forebodyConfig && rocketModID == forebodyRocketModID
				&& activeStages == forebodyActiveStages && activeStages != -1L) {
			return forebodyNose;
		}
		SymmetricComponent nose = null;
		for (RocketComponent comp : configuration.getActiveComponents()) {
			if (comp instanceof SymmetricComponent
					&& ((SymmetricComponent) comp).getPreviousSymmetricComponent() == null) {
				nose = (SymmetricComponent) comp;
				break;
			}
		}
		forebodyStartX.clear();
		forebodyConfig = configuration;
		forebodyRocketModID = rocketModID;
		forebodyActiveStages = activeStages;
		forebodyNose = nose;
		return nose;
	}

	/** Absolute x of the component's (first instance's) front, valid for the current forebodyNose key. */
	private double absoluteStartX(SymmetricComponent comp) {
		Double x = forebodyStartX.get(comp);
		if (x == null) {
			x = comp.toAbsolute(Coordinate.NUL)[0].getX();
			forebodyStartX.put(comp, x);
		}
		return x;
	}

	/** Bit i set when stage i is active; -1 (never cached) for 63 or more stages. */
	private static long activeStageMask(FlightConfiguration configuration) {
		int stageCount = configuration.getRocket().getStageCount();
		if (stageCount >= 63) {
			return -1L;
		}
		long mask = 0;
		for (int i = 0; i < stageCount; i++) {
			if (configuration.isStageActive(i)) {
				mask |= 1L << i;
			}
		}
		return mask;
	}

	@Override
	public StabilityForceBreakdown getForceAnalysis(FlightConfiguration configuration,
			FlightConditions conditions, WarningSet warnings) {
		ensureCalcMap(configuration);

		WarningSet actualWarnings = (warnings != null) ? warnings : ignoreWarningSet;
		bodyLiftSlope.clear();
		InstanceMap instances = configuration.getActiveInstances();

		Map<RocketComponent, AerodynamicForces> eachMap = new LinkedHashMap<>();
		Map<RocketComponent, AerodynamicForces> assemblyMap = new LinkedHashMap<>();

		calculateForceAnalysis(configuration, conditions, configuration.getRocket(), instances, eachMap,
				assemblyMap, actualWarnings);

		return new StabilityForceBreakdown(eachMap, assemblyMap);
	}

	@Override
	public void calculateDampingMoments(FlightConfiguration configuration, FlightConditions conditions,
			AerodynamicForces total) {
		ensureCalcMap(configuration);

		double pitchRate = conditions.getPitchRate();
		double yawRate = conditions.getYawRate();
		double velocity = conditions.getVelocity();
		double refLen = conditions.getRefLength();

		double damping = total.getPitchDampingDerivative();
		if (isLinearDampingDefined(damping)) {
			// Linear rotary damping Cm = (Cmq + Cm_alpha-dot) * q d / (2V) with the
			// strip-theory derivatives of calculateNonAxialForces (NACA TN 3788,
			// DATCOM 7.4.1), applied to the body angular rate as in the 6-DOF
			// projectile model of McCoy, "Modern Exterior Ballistics", ch. 9. For an
			// axisymmetric body the yaw derivatives equal the pitch ones. The derivative
			// is negative, so each moment carries the sign of its rate and
			// BarrowmanCalculator applies it against the rate. The moment vanishes with
			// the airspeed (q_dyn d / 2V is proportional to V), unlike the heuristic
			// below, whose q^2 form keeps damping a body that has nearly stopped. A
			// stiff decay (light stage, large fins) is handled by the stepper.
			double pitchDamping = 0;
			double yawDamping = 0;
			if (velocity > MathUtil.EPSILON) {
				pitchDamping = -damping * pitchRate * refLen / (2.0 * velocity);
				yawDamping = -damping * yawRate * refLen / (2.0 * velocity);
			}
			total.setPitchDampingMoment(pitchDamping);
			total.setYawDampingMoment(yawDamping);
		} else {
			// Fallback where no damping derivative is defined (no component with
			// positive CNa away from the pitch centre, or forces supplied by a listener):
			// upstream OpenRocket's quadratic heuristic, including its factor of 3.
			double mul = getDampingMultiplier(configuration, conditions, conditions.getPitchCenter().getX());
			mul *= DAMPING_MULTIPLIER;

			// Each damping moment is limited to the static moment magnitude so it cannot
			// reverse the motion within a step. The yaw moment used to be limited by the
			// signed Cyaw, which is zero for an axisymmetric rocket in the wind frame, so
			// yaw damping was identically zero; both now use the same limit.
			double limit = Math.hypot(total.getCm(), total.getCyaw());
			double pitchDampingMomentMagnitude = MathUtil.min(mul * pow2(pitchRate / velocity), total.getCm());
			double yawDampingMomentMagnitude = MathUtil.min(mul * pow2(yawRate / velocity), limit);

			total.setPitchDampingMoment(MathUtil.sign(pitchRate) * pitchDampingMomentMagnitude);
			total.setYawDampingMoment(MathUtil.sign(yawRate) * yawDampingMomentMagnitude);
		}

		// Phase 11a: Magnus force & moment derivatives.
		// HEURISTIC, not a published estimate: Cy_p_alpha = -(2/3) * CNa_body with the
		// body CNa taken as a fixed fraction of the total, acting at the overall CP. It
		// only sets the order of magnitude and sign of the Magnus side force of a
		// spinning body; a validated method (e.g. the boundary-layer models of McCoy,
		// "Modern Exterior Ballistics", ch. 10) would replace it.
		double cnaTotal = total.getCP().getWeight();
		double xCP = total.getCP().getX();
		double xCG = conditions.getPitchCenter().getX();
		double cyPa = -(2.0 / 3.0) * (cnaTotal * MAGNUS_BODY_CNA_FRACTION);
		double cnPa = cyPa * (xCP - xCG) / refLen;

		total.setCyPa(cyPa);
		total.setCnPa(cnPa);
	}

	@Override
	public void checkGeometry(FlightConfiguration configuration, RocketComponent component, WarningSet warnings) {
		WarningSet actualWarnings = (warnings != null) ? warnings : ignoreWarningSet;

		Queue<RocketComponent> queue = new LinkedList<>();
		addDirectChildStagesToQueue(configuration, queue, component);

		SymmetricComponent prevComp = null;
		if ((component instanceof ComponentAssembly) &&
				(!(component instanceof Rocket)) &&
				(component.getChildCount() > 0)) {
			prevComp = ((SymmetricComponent) (component.getChild(0))).getPreviousSymmetricComponent();
		}

		while (queue.peek() != null) {
			RocketComponent comp = queue.poll();
			if ((comp instanceof SymmetricComponent) ||
					((comp instanceof AxialStage) &&
							!(comp instanceof ParallelStage))) {
				addDirectChildStagesToQueue(configuration, queue, comp);

				if (comp instanceof SymmetricComponent) {
					SymmetricComponent sym = (SymmetricComponent) comp;
					if (prevComp == null) {
						if (sym.getForeRadius() - sym.getThickness() > MathUtil.EPSILON) {

							// only record open airframe warning if it's the sustainer or it has a recovery device
							boolean sustainer = configuration.isStageActive(0);
							boolean hasRecoveryDevice = configuration.getBottomStage().hasRecoveryDevice();

							if (sustainer || hasRecoveryDevice) {
								actualWarnings.add(Warning.OPEN_AIRFRAME_FORWARD, sym);
							}
						}
					} else {
						if (!UnitGroup.UNITS_LENGTH.getDefaultUnit().toStringUnit(2.0 * sym.getForeRadius())
								.equals(UnitGroup.UNITS_LENGTH.getDefaultUnit()
										.toStringUnit(2.0 * prevComp.getAftRadius()))) {
							actualWarnings.add(Warning.DIAMETER_DISCONTINUITY, prevComp, sym);
						}

						if ((sym.getLength() < MathUtil.EPSILON) ||
							(sym.getAftRadius() < MathUtil.EPSILON && sym.getForeRadius() < MathUtil.EPSILON)) {
							actualWarnings.add(Warning.ZERO_VOLUME_BODY, sym);
						}

						double symXfore = sym.toAbsolute(Coordinate.NUL)[0].getX();
						double prevXfore = prevComp.toAbsolute(Coordinate.NUL)[0].getX();

						double symXaft = sym.toAbsolute(new Coordinate(comp.getLength(), 0, 0, 0))[0].getX();
						double prevXaft = prevComp.toAbsolute(new Coordinate(prevComp.getLength(), 0, 0, 0))[0].getX();

						if (!UnitGroup.UNITS_LENGTH.getDefaultUnit().toStringUnit(symXfore)
								.equals(UnitGroup.UNITS_LENGTH.getDefaultUnit().toStringUnit(prevXaft))) {
							if (symXfore > prevXaft) {
								actualWarnings.add(Warning.AIRFRAME_GAP, prevComp, sym);
							} else {
								if ((symXfore >= prevXfore) &&
										((symXaft >= prevXaft) || (sym.getNextSymmetricComponent() == null))) {
									actualWarnings.add(Warning.AIRFRAME_OVERLAP, prevComp, sym);
								} else {
									SymmetricComponent firstComp = prevComp;
									SymmetricComponent scout = prevComp;
									while (scout != null) {
										firstComp = scout;
										scout = scout.getPreviousSymmetricComponent();
									}
									double firstCompXfore = firstComp.toAbsolute(Coordinate.NUL)[0].getX();

									SymmetricComponent lastComp = sym;
									scout = sym;
									while (scout != null) {
										lastComp = scout;
										scout = scout.getNextSymmetricComponent();
									}
									double lastCompXaft = lastComp
											.toAbsolute(new Coordinate(lastComp.getLength(), 0, 0, 0))[0].getX();

									if (lastCompXaft <= firstCompXfore) {
										actualWarnings.add(Warning.PODSET_FORWARD, comp.getParent());
									} else {
										actualWarnings.add(Warning.PODSET_OVERLAP, comp.getParent());
									}
								}

							}
						} else {
							RocketComponent prevCompParent = prevComp.getParent();
							RocketComponent compParent = comp.getParent();
							int prevCompPos = prevCompParent.getChildPosition(prevComp);
							RocketComponent nextComp = prevCompPos + 1 >= prevCompParent.getChildCount() ? null
									: prevCompParent.getChild(prevCompPos + 1);
							if ((compParent instanceof PodSet || compParent instanceof ParallelStage) &&
									MathUtil.equals(symXfore, prevXaft) && (compParent.getParent() == nextComp)) {
								actualWarnings.add(Warning.PODSET_OVERLAP, comp.getParent());
							}
						}
					}
					prevComp = sym;
				}
			} else if ((comp instanceof PodSet) || (comp instanceof ParallelStage)) {
				checkGeometry(configuration, comp, actualWarnings);
			}
		}
	}

	/**
	 * Set the shock geometry for the current calculation pass.
	 * Called by BarrowmanCalculator before each aero computation.
	 *
	 * @param shockGeometry pre-computed shock geometry, or null for subsonic
	 */
	public void setShockGeometry(ShockGeometry shockGeometry) {
		this.shockGeometry = shockGeometry;
	}

	@Override
	public void voidAerodynamicCache() {
		calcMap = null;
		cacheDiameter = -1;
		cacheLength = -1;
		shockGeometry = null;
		forebodyConfig = null;
	}

	private AerodynamicForces calculateComponentNonAxialForces(FlightConditions conditions, RocketComponent comp,
			RocketComponentCalc calcObj, List<InstanceContext> contextList, WarningSet warnings) {
		AerodynamicForces componentForces = new AerodynamicForces().zero();
		double refLength = conditions.getRefLength();
		double xPitch = conditions.getPitchCenter().getX();
		double cmq = 0;
		// Supersonic linear-theory terms (see linearTheoryDampingWeight): the chord-scale terms of
		// fins and the slender-body apparent mass of bodies, weighted in over the transonic band
		double wLinear = linearTheoryDampingWeight(conditions.getMach());
		double stripCmq = 0;
		double linearCmq = 0;
		double linearCmAlphaDot = 0;
		boolean modelled = calcObj instanceof FinSetCalc || calcObj instanceof SymmetricComponentCalc;
		double crossFlowFraction = wLinear > 0 && comp instanceof BodyTube
				? crossFlowAreaFraction((BodyTube) comp, conditions.getRefArea())
				: 0;

		for (InstanceContext context : contextList) {
			AerodynamicForces instanceForces = new AerodynamicForces().zero();
			calcObj.calculateNonaxialForces(conditions, context.transform, instanceForces, warnings);

			CoordinateIF cpInst = instanceForces.getCP();
			CoordinateIF cpAbs = context.transform.transform(cpInst);
			cpAbs = cpAbs.setY(0.0).setZ(0.0);

			instanceForces.setCP(cpAbs);
			double cNInst = instanceForces.getCN();
			instanceForces.setCm(cNInst * instanceForces.getCP().getX() / refLength);

			// Strip-theory pitch damping: a lifting surface at arm l from the pitch
			// centre sees an incidence change q*l/V, giving Cmq = -2 CNa (l/d)^2 per
			// unit q*d/(2V) (Tobak & Wehrend, NACA TN 3788; DATCOM 7.4.1). Only
			// positive-lift contributions are counted, as in the original
			// implementation (a negative-CNa boattail would otherwise anti-damp).
			double cna = cpAbs.getWeight();
			if (cna > 0 && Double.isFinite(cpAbs.getX())) {
				double arm = cpAbs.getX() - xPitch;
				cmq += -2.0 * cna * arm * arm / (refLength * refLength);
				if (wLinear > 0 && calcObj instanceof FinSetCalc) {
					double[] p = ((FinSetCalc) calcObj).getPitchDampingPlanform();
					if (p != null) {
						// Chord-scale fin terms, SupersonicFinDamping: 2 CNa (c_r / d)^2 times the
						// q and alpha-dot functions of the pitch centre's distance from the center of
						// pressure the strip term uses, in root chords
						double xRootLE = context.transform.transform(new Coordinate(p[0], 0, 0)).getX();
						double chord = p[1];
						double[] terms = SupersonicFinDamping.chordTerms(p[2], p[3], p[4], p[5],
								(xPitch - xRootLE) / chord, (cpAbs.getX() - xRootLE) / chord);
						double scale = 2.0 * cna * chord * chord / (refLength * refLength);
						linearCmq += scale * terms[0];
						linearCmAlphaDot += scale * terms[1];
					}
				}
			}
			if (wLinear > 0 && calcObj instanceof SymmetricComponentCalc && comp instanceof BodyTube) {
				// Slender-body apparent mass of the cylinders: a section carrying the cross-flow
				// mass m' per unit length takes V m' (d w / dx) of normal force, so both Cmq and
				// Cm_alpha-dot gain -2 m' integral (x - x_m) dx / (rho A_ref d^2 / 2) (Munk; Bryson,
				// J. Aeronaut. Sci. 20, 1953). The strip term above is the lift on area changes;
				// this is the part on every section. On a cylinder the incidence varies over the
				// body length, slowly against beta r, so the quasi-cylindrical result is the
				// slender one at any Mach; on a nose it is not: for cones the exact linear theory
				// (Tobak & Wehrend, NACA TN 3788) falls from the slender value as beta tan(theta)
				// grows (to 0.6 of it at beta tan(theta) = 0.4), so noses and transitions keep the
				// strip term alone. m' is the cross-flow mass the modelled forebody lift has put
				// into the stream (crossFlowAreaFraction).
				double[] vm = ((SymmetricComponentCalc) calcObj).getVolumeMoments();
				if (vm[0] > 0 && crossFlowFraction > 0) {
					double xc = context.transform.transform(new Coordinate(vm[1] / vm[0], 0, 0)).getX();
					double j = -4.0 * crossFlowFraction * vm[0] * (xc - xPitch)
							/ (conditions.getRefArea() * refLength * refLength);
					linearCmq += j;
					linearCmAlphaDot += j;
				}
			}

			componentForces.merge(instanceForces);
		}

		componentForces.setComponent(comp);
		if (comp instanceof SymmetricComponent && !contextList.isEmpty()) {
			bodyLiftSlope.put(comp, componentForces.getCP().getWeight() / contextList.size());
		}
		if (wLinear > 0) {
			stripCmq = cmq;
			cmq = stripCmq + wLinear * linearCmq;
			double heuristic = CM_ALPHA_DOT_OVER_CMQ * stripCmq;
			componentForces.setCmAlphaDot(modelled ? (1 - wLinear) * heuristic + wLinear * linearCmAlphaDot
					: heuristic);
		}
		componentForces.setCmq(cmq);

		return componentForces;
	}

	/**
	 * Lift-curve slope (per instance) of each symmetric component evaluated so far in the current
	 * pass, for {@link #crossFlowAreaFraction}. Components are evaluated in tree order, nose first,
	 * so a body tube finds every active component ahead of it here.
	 */
	private final Map<RocketComponent, Double> bodyLiftSlope = new IdentityHashMap<>();

	/**
	 * Cross-flow area of a body tube's slender-body apparent mass as a fraction of its own
	 * cross-section S. By Munk's momentum theorem the normal force on the body ahead of a station is
	 * the rate at which it puts cross-flow momentum into the stream, N = rho V^2 alpha S_c, so the
	 * cross-flow mass a cylinder carries is rho S_c with S_c = A_ref C_N,alpha / 2 summed over the
	 * body components ahead of it (the noses, transitions and tubes of its own stack). With a pointed
	 * nose this is S (C_N,alpha = 2 S / A_ref); a blunt-truncated nose, whose flat face carries no
	 * lift in the model, leaves the cylinder the cross-flow mass of the annulus only. Using rho S
	 * there credited the cylinder with momentum the modelled forebody never generated: half the
	 * cylinder term is the reaction to the forebody's strip lift (integral (x - x_m) dx over the
	 * cylinder = ((x_2 - x_m)^2 - (x_1 - x_m)^2) / 2), and without that lift it is left unbalanced, so a
	 * long body ahead of the CG was anti-damped (+270 against -236 of nose strip at any supersonic
	 * Mach on campaign seed 25042221; Cmq &gt; 0 from M 6.4 and M 9.5 where the fin damping falls as
	 * 1 / beta, seeds 26008857 and 25042221). With the matched mass the forebody strip and the
	 * cylinder terms are damping together for any pitch centre. The fraction is held to [0, 1]:
	 * far down a cylinder linear theory gives the slender cross-flow mass rho S whatever lift the
	 * nose carried in its pressure field.
	 */
	private double crossFlowAreaFraction(BodyTube tube, double refArea) {
		double area = Math.PI * pow2(tube.getOuterRadius());
		if (!(area > 0) || !(refArea > 0)) {
			return 0;
		}
		double slope = 0;
		for (SymmetricComponent c = tube.getPreviousSymmetricComponent(); c != null; c = c
				.getPreviousSymmetricComponent()) {
			Double s = bodyLiftSlope.get(c);
			if (s == null) {
				// not active in this configuration (a lower stage flying alone): its front is the nose
				break;
			}
			if (Double.isFinite(s)) {
				slope += s;
			}
		}
		return MathUtil.clamp(slope * refArea / (2 * area), 0, 1);
	}

	/**
	 * Mach number from which the supersonic linear-theory pitch damping is blended in. The band
	 * M 0.8-1.1 spans the transonic range where neither model holds (the same lower end as the
	 * fin-body interference blend). Over a narrower band the chord-scale pitch-rate term of fins
	 * that straddle the CG, which the strip sum lacks, changed Cmq by more than 3 % per 0.002 of
	 * Mach (campaign seed 9001031).
	 */
	static final double DAMPING_BLEND_START_MACH = 0.8;

	/**
	 * Weight of the supersonic linear-theory pitch damping against the subsonic model (the strip
	 * sum with Cm_alpha-dot = 0.4 Cmq): 0 up to M 0.8, 1 from
	 * {@link FinSetCalc#DAMPING_LINEAR_THEORY_MACH} (M 1.1), smoothstep between, so the derivative
	 * is C1 in Mach.
	 */
	static double linearTheoryDampingWeight(double mach) {
		if (!AblationConfig.linearTheoryPitchDamping || !(mach > DAMPING_BLEND_START_MACH)) {
			return 0;
		}
		double t = (mach - DAMPING_BLEND_START_MACH)
				/ (FinSetCalc.DAMPING_LINEAR_THEORY_MACH - DAMPING_BLEND_START_MACH);
		if (t >= 1) {
			return 1;
		}
		return t * t * (3 - 2 * t);
	}

	private AerodynamicForces calculateForceAnalysis(FlightConfiguration configuration, FlightConditions conds,
			RocketComponent comp,
			InstanceMap instances,
			Map<RocketComponent, AerodynamicForces> eachForces,
			Map<RocketComponent, AerodynamicForces> assemblyForces,
			WarningSet warnings) {
		AerodynamicForces aggregateForces = new AerodynamicForces().zero();
		aggregateForces.setComponent(comp);

		if (comp.isAerodynamic() || comp instanceof ComponentAssembly) {
			RocketComponentCalc calcObj = calcMap.get(comp);
			if (calcObj == null) {
				throw new NullPointerException("Could not find a CalculationObject for aerodynamic Component!: "
						+ comp.getComponentName());
			} else {
				// Pass shock geometry to component calc (Phase 3b)
				calcObj.setShockGeometry(shockGeometry);

				List<InstanceContext> contextList = instances.get(comp);
				AerodynamicForces last = reuseLastForces ? lastForces.get(comp) : null;
				AerodynamicForces compForces = last != null ? last.clone()
						: calculateComponentNonAxialForces(conds, comp, calcObj, contextList, warnings);
				eachForces.put(comp, compForces);
				aggregateForces.merge(compForces);
			}
		}

		for (RocketComponent child : comp.getChildren()) {
			if (child instanceof AxialStage && !configuration.isStageActive(child.getStageNumber())) {
				for (AxialStage childStage : child.getTopLevelChildStages()) {
					if (configuration.isStageActive(childStage.getStageNumber())) {
						AerodynamicForces childForces = calculateForceAnalysis(configuration, conds, childStage, instances,
								eachForces, assemblyForces, warnings);
						if (childForces != null) {
							aggregateForces.merge(childForces);
						}
					}
				}
				continue;
			}

			AerodynamicForces childForces = calculateForceAnalysis(configuration, conds, child, instances, eachForces,
					assemblyForces, warnings);

			if (childForces != null) {
				aggregateForces.merge(childForces);
			}
		}

		assemblyForces.put(comp, aggregateForces);

		return assemblyForces.get(comp);
	}

	private void addDirectChildStagesToQueue(FlightConfiguration configuration, Queue<RocketComponent> queue,
			RocketComponent comp) {
		for (RocketComponent child : comp.getChildren()) {
			if (child instanceof AxialStage && !configuration.isStageActive(child.getStageNumber())) {
				for (AxialStage childStage : child.getTopLevelChildStages()) {
					if (configuration.isStageActive(childStage.getStageNumber())) {
						queue.add(childStage);
					}
				}
				continue;
			}
			queue.add(child);
		}
	}

	private double getDampingMultiplier(FlightConfiguration configuration, FlightConditions conditions, double cgx) {
		if (cacheDiameter < 0) {
			double area = 0;
			cacheLength = 0;
			cacheDiameter = 0;

			for (RocketComponent c : configuration.getActiveComponents()) {
				if (c instanceof SymmetricComponent) {
					SymmetricComponent s = (SymmetricComponent) c;
					area += s.getComponentPlanformArea();
					cacheLength += s.getLength();
				}
			}
			if (cacheLength > 0) {
				cacheDiameter = area / cacheLength;
			}
		}

		double mul = 0.275 * cacheDiameter / (conditions.getRefArea() * conditions.getRefLength());
		mul *= (MathUtil.pow4(cgx) + MathUtil.pow4(cacheLength - cgx));

		for (RocketComponent c : configuration.getActiveComponents()) {
			if (c instanceof FinSet) {
				FinSet f = (FinSet) c;
				mul += 0.6 * Math.min(f.getFinCount(), 4) * f.getPlanformArea() *
						MathUtil.pow3(Math.abs(f.toAbsolute(new Coordinate(
								((FinSetCalc) calcMap.get(f)).getMidchordPos()))[0].getX()
								- cgx)) /
						(conditions.getRefArea() * conditions.getRefLength());
			}
		}

		return mul;
	}

	private void ensureCalcMap(FlightConfiguration configuration) {
		if (calcMap == null) {
			buildCalcMap(configuration);
		}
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
