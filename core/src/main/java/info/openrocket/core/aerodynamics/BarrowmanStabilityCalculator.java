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
import info.openrocket.core.logging.Warning;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.AxialStage;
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
	 * {@link #getDampingMultiplier}. Upstream OpenRocket applies the same factor of 3
	 * ("Higher damping yields much more realistic apogee turn"); it is not a fork tuning.
	 */
	static final double DAMPING_MULTIPLIER = 3.0;

	/**
	 * Transonic augmentation of the strip-theory Cmq:
	 *   k_transonic = 1.0 + TRANSONIC_CMQ_PEAK * exp(-((M-1)/TRANSONIC_CMQ_SIGMA)^2)
	 * giving 3.5 at M=1.0. Heuristic for the transonic pitch-damping peak of finned
	 * bodies; it overpredicts the Basic Finner range data near M 1.05-1.12
	 * (see BasicFinnerCmqBenchmarkTest).
	 */
	static final double TRANSONIC_CMQ_PEAK = 2.5;
	static final double TRANSONIC_CMQ_SIGMA = 0.15;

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

	/**
	 * Selects the applied pitch/yaw damping model: true for the linear strip-theory
	 * model (Cmq + Cm_alpha-dot) * q d / (2V), false for upstream's quadratic
	 * heuristic.
	 * <p>
	 * The heuristic stays the applied model. The linear model was evaluated: corpus
	 * apogee accuracy was marginally better (SimVReal MAE 4.38 % vs 4.45 %,
	 * sounding-rocket corpus 29.4 % vs 29.3 %), but with the explicit RK4 stepper it
	 * made several stock simulations fail ("Simulation values exceeded limits" for
	 * light separated stages with large fins, whose damping time constant falls below
	 * the step size) and it delayed the divergence of unstable boosters. It needs a
	 * stiffness-aware (implicit or step-limited) application in the stepper first.
	 * The derivatives are still computed, at no extra cost, and exposed through
	 * {@link AerodynamicForces#getCmq()}, {@link AerodynamicForces#getCmAlphaDot()} and
	 * {@link AerodynamicForces#getPitchDampingDerivative()}.
	 */
	static final boolean LINEAR_DAMPING = false;

	/** Body length behind the nose counted as forebody, in reference diameters. */
	private static final double FOREBODY_BODY_CALIBERS = 2.0;

	private final WarningSet ignoreWarningSet = new WarningSet();

	private Map<RocketComponent, RocketComponentCalc> calcMap = null;
	private double cacheDiameter = -1;
	private double cacheLength = -1;

	/** Current shock geometry for the calculation pass (Phase 3b). */
	private ShockGeometry shockGeometry = null;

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

		InstanceMap imap = configuration.getActiveInstances();
		AerodynamicForces assemblyForces = new AerodynamicForces().zero();
		Map<RocketComponent, AerodynamicForces> symmetricForces = new IdentityHashMap<>();
		double cmq = 0;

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
			assemblyForces.merge(componentForces);
			cmq += componentForces.getCmq();
			if (comp instanceof SymmetricComponent) {
				symmetricForces.put(comp, componentForces);
			}
		}

		// Pitch damping derivatives from the per-component lift already computed above,
		// so that they cost nothing extra per aerodynamic evaluation.
		cmq *= transonicCmqFactor(conditions.getMach());
		assemblyForces.setCmq(cmq);
		assemblyForces.setCmAlphaDot(CM_ALPHA_DOT_OVER_CMQ * cmq);

		setForebodyNormalForce(configuration, conditions, symmetricForces, assemblyForces);

		return assemblyForces;
	}

	/**
	 * Transonic augmentation factor of Cmq; see {@link #TRANSONIC_CMQ_PEAK}.
	 */
	static double transonicCmqFactor(double mach) {
		double u = (mach - 1.0) / TRANSONIC_CMQ_SIGMA;
		return 1.0 + TRANSONIC_CMQ_PEAK * Math.exp(-u * u);
	}

	/**
	 * Record the normal force acting on the forebody -- the nose plus the first
	 * {@link #FOREBODY_BODY_CALIBERS} reference diameters of the body behind it -- and
	 * the axial position at which it acts. The asymmetric forebody vortex side force
	 * at high angle of attack scales with this load (Ericsson &amp; Reding, "Asymmetric
	 * Vortex Shedding from Bodies of Revolution", AIAA Progress in Astronautics and
	 * Aeronautics Vol. 104, 1986; Champigny, AGARD CP-536, 1994).
	 */
	private static void setForebodyNormalForce(FlightConfiguration configuration, FlightConditions conditions,
			Map<RocketComponent, AerodynamicForces> symmetricForces, AerodynamicForces total) {
		SymmetricComponent nose = null;
		for (RocketComponent comp : configuration.getActiveComponents()) {
			if (comp instanceof SymmetricComponent
					&& ((SymmetricComponent) comp).getPreviousSymmetricComponent() == null) {
				nose = (SymmetricComponent) comp;
				break;
			}
		}
		if (nose == null) {
			total.setForebodyNormalForce(0, 0);
			return;
		}

		double noseStart = nose.toAbsolute(Coordinate.NUL)[0].getX();
		double forebodyEnd = noseStart + nose.getLength() + FOREBODY_BODY_CALIBERS * conditions.getRefLength();
		double cn = 0;
		double moment = 0;
		for (SymmetricComponent comp = nose; comp != null; comp = comp.getNextSymmetricComponent()) {
			double start = comp.toAbsolute(Coordinate.NUL)[0].getX();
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

	@Override
	public StabilityForceBreakdown getForceAnalysis(FlightConfiguration configuration,
			FlightConditions conditions, WarningSet warnings) {
		ensureCalcMap(configuration);

		WarningSet actualWarnings = (warnings != null) ? warnings : ignoreWarningSet;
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

		if (LINEAR_DAMPING) {
			// Linear rotary damping Cm = (Cmq + Cm_alpha-dot) * q d / (2V) with the
			// strip-theory derivatives of calculateNonAxialForces (NACA TN 3788,
			// DATCOM 7.4.1); for an axisymmetric body the yaw derivatives equal the
			// pitch ones. The derivatives are negative, so the moments oppose the rates.
			double damping = total.getPitchDampingDerivative();
			double pitchDamping = 0;
			double yawDamping = 0;
			if (velocity > MathUtil.EPSILON && Double.isFinite(damping)) {
				pitchDamping = -damping * pitchRate * refLen / (2.0 * velocity);
				yawDamping = -damping * yawRate * refLen / (2.0 * velocity);
			}
			total.setPitchDampingMoment(pitchDamping);
			total.setYawDampingMoment(yawDamping);
		} else {
			// Upstream OpenRocket's quadratic heuristic, including its factor of 3.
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
	}

	private AerodynamicForces calculateComponentNonAxialForces(FlightConditions conditions, RocketComponent comp,
			RocketComponentCalc calcObj, List<InstanceContext> contextList, WarningSet warnings) {
		AerodynamicForces componentForces = new AerodynamicForces().zero();
		double refLength = conditions.getRefLength();
		double xPitch = conditions.getPitchCenter().getX();
		double cmq = 0;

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
			}

			componentForces.merge(instanceForces);
		}

		componentForces.setComponent(comp);
		componentForces.setCmq(cmq);

		return componentForces;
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
				AerodynamicForces compForces = calculateComponentNonAxialForces(conds, comp, calcObj, contextList,
						warnings);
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
		calcMap = new HashMap<>();

		for (RocketComponent comp : configuration.getAllComponents()) {
			if (!comp.isAerodynamic() && !(comp instanceof ComponentAssembly)) {
				continue;
			}

			RocketComponentCalc calcObj = (RocketComponentCalc) Reflection.construct(
					BARROWMAN_PACKAGE,
					comp,
					BARROWMAN_SUFFIX,
					comp);

			calcMap.put(comp, calcObj);
		}
	}
}
