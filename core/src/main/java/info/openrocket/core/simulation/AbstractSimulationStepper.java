package info.openrocket.core.simulation;

import java.util.Collection;
import java.util.List;
import java.util.Map;

import info.openrocket.core.aerodynamics.AblationConfig;
import info.openrocket.core.aerodynamics.AerodynamicCalculator;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.CoordinateIF;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.BarrowmanStabilityCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.motor.Motor;
import info.openrocket.core.motor.MotorConfiguration;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.masscalc.MassCalculator;
import info.openrocket.core.masscalc.RigidBody;
import info.openrocket.core.models.atmosphere.AtmosphericConditions;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.MotorMount;
import info.openrocket.core.rocketcomponent.ParallelStage;
import info.openrocket.core.rocketcomponent.PodSet;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.SymmetricComponent;
import info.openrocket.core.simulation.exception.SimulationException;
import info.openrocket.core.simulation.listeners.SimulationListenerHelper;
import info.openrocket.core.util.BugException;
import info.openrocket.core.util.MathUtil;
import info.openrocket.core.util.ModID;
import info.openrocket.core.util.Quaternion;
import info.openrocket.core.util.Rotation2D;
import info.openrocket.core.util.MutableCoordinate;

public abstract class AbstractSimulationStepper implements SimulationStepper {
	private static final Logger log = LoggerFactory.getLogger(AbstractSimulationStepper.class);

	protected static final double MIN_TIME_STEP = 0.001;

	private final MutableCoordinate tempVelocity = new MutableCoordinate();
	private final MutableCoordinate tempRotation = new MutableCoordinate();

	/*
	 * calculate acceleration at a given point in time
	 *
	 */
	abstract void calculateAcceleration(SimulationStatus status, DataStore store) throws SimulationException;

	/**
	 * Calculate the flight conditions for the current rocket status.
	 * Listeners can override these if necessary.
	 * <p>
	 * Additionally the fields thetaRotation and lateralPitchRate are defined in
	 * the data store, and can be used after calling this method.
	 */
	protected void calculateFlightConditions(SimulationStatus status, DataStore store)
			throws SimulationException {

		// Call pre listeners, allow complete override
		store.flightConditions = SimulationListenerHelper.firePreFlightConditions(
				status);
		if (store.flightConditions != null) {
			// Compute the store values
			store.thetaRotation = new Rotation2D(store.flightConditions.getTheta());
			store.lateralPitchRate = Math.hypot(store.flightConditions.getPitchRate(), store.flightConditions.getYawRate());
			return;
		}

		//// Atmospheric conditions
		AtmosphericConditions atmosphere = modelAtmosphericConditions(status);
		store.flightConditions = new FlightConditions(status.getConfiguration());
		store.flightConditions.setAtmosphericConditions(atmosphere);
		// Propagate RASAero Turbulence=True flag (if set) so the skin-friction
		// calculator forces a fully-turbulent boundary layer from x=0.
		store.flightConditions.setForceTurbulentBL(
				status.getSimulationConditions().isForceTurbulentBL());
		// Skin temperature for the supersonic skin friction (NaN = adiabatic wall)
		SkinTemperatureModel skin = status.getSkinTemperature();
		store.flightConditions.setWallTemperature(
				skin != null ? skin.getSurfaceTemperature(status.getConfiguration()) : Double.NaN);
		// The rotary derivatives (pitch/yaw damping, Magnus yaw moment) are taken about the
		// pitch centre, which is the CG in flight; left unset it was the nose tip, which
		// made the damping arms the distance from the nose instead of from the CG.
		if (store.rocketMass != null) {
			store.flightConditions.setPitchCenter(new Coordinate(store.rocketMass.getCM().getX()));
		}


		//// Local wind speed and direction
		store.windVelocity = modelWindVelocity(status);
		MutableCoordinate airSpeed = tempVelocity;
		airSpeed.set(status.getRocketVelocity());
		airSpeed.add(store.windVelocity);
		status.getRocketOrientationQuaternion().invRotateInPlace(airSpeed);

		// Lateral direction:
		double len = MathUtil.hypot(airSpeed.getX(), airSpeed.getY());
		if (len > 0.0001) {
			store.thetaRotation = new Rotation2D(airSpeed.getY() / len, airSpeed.getX() / len);
			store.flightConditions.setTheta(Math.atan2(airSpeed.getY(), airSpeed.getX()));
		} else {
			store.thetaRotation = Rotation2D.ID;
			store.flightConditions.setTheta(0);
		}

		double velocity = airSpeed.length();
		store.flightConditions.setVelocity(velocity);
		if (velocity > 0.01) {
			// aoa must be calculated from the monotonous cosine
			// sine can be calculated by a simple division
			store.flightConditions.setAOA(Math.acos(airSpeed.getZ() / velocity), len / velocity);
		} else {
			store.flightConditions.setAOA(0);
		}

		// Roll, pitch and yaw rate
		MutableCoordinate rot = tempRotation;
		rot.set(status.getRocketRotationVelocity());
		status.getRocketOrientationQuaternion().invRotateInPlace(rot);
		store.thetaRotation.invRotateZInPlace(rot);

		store.flightConditions.setRollRate(rot.getZ());
		if (len < 0.001) {
			store.flightConditions.setPitchRate(0);
			store.flightConditions.setYawRate(0);
			store.lateralPitchRate = 0;
		} else {
			store.flightConditions.setPitchRate(rot.getY());
			store.flightConditions.setYawRate(rot.getX());
			// TODO: LOW: set this as power of two?
			store.lateralPitchRate = MathUtil.hypot(rot.getX(), rot.getY());
		}

		// Call post listeners
		FlightConditions c = SimulationListenerHelper.firePostFlightConditions(
				status, store.flightConditions);
		if (c != store.flightConditions) {
			// Listeners changed the values, recalculate data store
			store.flightConditions = c;
			store.thetaRotation = new Rotation2D(store.flightConditions.getTheta());
			store.lateralPitchRate = Math.hypot(store.flightConditions.getPitchRate(), store.flightConditions.getYawRate());
		}
	}

	/**
	 * Compute the atmospheric conditions, allowing listeners to override.
	 *
	 * @param status the simulation status
	 * @throws SimulationException if a listener throws SimulationException
	 * @return            the atmospheric conditions to use
	 */
	protected AtmosphericConditions modelAtmosphericConditions(SimulationStatus status) throws SimulationException {
		AtmosphericConditions conditions;

		// Call pre-listener
		conditions = SimulationListenerHelper.firePreAtmosphericModel(status);
		if (conditions != null) {
			return conditions;
		}

		// Compute conditions
		double altitude = status.getRocketPosition().getZ() + status.getSimulationConditions().getLaunchSite().getAltitude();
		conditions = status.getSimulationConditions().getAtmosphericModel().getConditions(altitude);

		// Call post-listener
		conditions = SimulationListenerHelper.firePostAtmosphericModel(status, conditions);

		checkNaN(conditions.getPressure(), "conditions.getPressure()");
		checkNaN(conditions.getTemperature(), "conditions.getTemperature()");

		return conditions;
	}

	/**
	 * Compute the wind to use, allowing listeners to override.
	 *
	 * @param status the simulation status
	 * @throws SimulationException if a listener throws SimulationException
	 * @return            the wind conditions to use
	 */
	protected CoordinateIF modelWindVelocity(SimulationStatus status) throws SimulationException {
		CoordinateIF wind;

		// Call pre-listener
		wind = SimulationListenerHelper.firePreWindModel(status);
		if (wind != null) {
			return wind;
		}

		// Compute conditions
		double altitudeAGL = status.getRocketPosition().getZ();
		double altitudeMSL = altitudeAGL + status.getSimulationConditions().getLaunchSite().getAltitude();
		wind = status.getSimulationConditions().getWindModel().getWindVelocity(status.getSimulationTime(), altitudeMSL, altitudeAGL);

		// Call post-listener
		wind = SimulationListenerHelper.firePostWindModel(status, wind);

		checkNaN(wind, "wind");

		return wind;
	}

	/**
	 * Compute the gravity to use, allowing listeners to override.
	 *
	 * @param status the simulation status
	 * @throws SimulationException if a listener throws SimulationException
	 * @return            the gravitational acceleration to use
	 */
	protected double modelGravity(SimulationStatus status) throws SimulationException {
		double gravity;

		// Call pre-listener
		gravity = SimulationListenerHelper.firePreGravityModel(status);
		if (!Double.isNaN(gravity)) {
			return gravity;
		}

		// Compute conditions
		gravity = status.getSimulationConditions().getGravityModel().getGravity(status.getRocketWorldPosition());

		// Call post-listener
		gravity = SimulationListenerHelper.firePostGravityModel(status, gravity);

		checkNaN(gravity, "gravity");

		return gravity;
	}

	/**
	 * Compute the mass data to use, allowing listeners to override.
	 *
	 * @param status the simulation status
	 * @throws SimulationException if a listener throws SimulationException
	 * @return            the mass data to use
	 */
	protected RigidBody calculateStructureMass(SimulationStatus status) throws SimulationException {
		RigidBody structureMass;

		// Call pre-listener
		structureMass = SimulationListenerHelper.firePreMassCalculation(status);
		if (structureMass != null) {
			return structureMass;
		}

		structureMass = structureMassOf(status.getConfiguration());

		// Call post-listener
		structureMass = SimulationListenerHelper.firePostMassCalculation(status, structureMass);

		checkNaN(structureMass.getCenterOfMass(), "structureMass.getCenterOfMass()");
		checkNaN(structureMass.getLongitudinalInertia(), "structureMass.getLongitudinalInertia()");
		checkNaN(structureMass.getRotationalInertia(), "structureMass.getRotationalInertia()");

		return structureMass;
	}

	/**
	 * {@link MassCalculator#calculateStructure} of the configuration, reused while nothing
	 * it depends on has changed.
	 * <p>
	 * The structure mass (no motors) is a function of the component tree, every component's
	 * properties and which stages are active, and of nothing that changes during a flight;
	 * but the steppers ask for it at every stage of every step. It is recomputed whenever the
	 * configuration object, the rocket's modification ID (changed by every component change)
	 * or the set of active stages differs from the cached one. {@link RigidBody} is immutable,
	 * so the same object can be returned again. Steppers belong to one simulation and run on
	 * one thread, so no synchronisation is needed.
	 */
	private RigidBody structureMassOf(FlightConfiguration config) {
		ModID rocketModID = config.getRocket().getModID();
		long activeStages = activeStageMask(config);
		if (config == structureMassConfig && rocketModID == structureMassRocketModID
				&& activeStages == structureMassActiveStages && activeStages != UNCACHEABLE_STAGES) {
			return structureMassCached;
		}
		RigidBody structureMass = MassCalculator.calculateStructure(config);
		structureMassConfig = config;
		structureMassRocketModID = rocketModID;
		structureMassActiveStages = activeStages;
		structureMassCached = structureMass;
		return structureMass;
	}

	/** Marks a stage set that does not fit the mask; such configurations are never cached. */
	private static final long UNCACHEABLE_STAGES = -1L;

	/** Bit i set when stage i is active, as {@link FlightConfiguration#isStageActive} reports it. */
	private static long activeStageMask(FlightConfiguration config) {
		int stageCount = config.getRocket().getStageCount();
		if (stageCount >= 63) {
			return UNCACHEABLE_STAGES;
		}
		long mask = 0;
		for (int i = 0; i < stageCount; i++) {
			if (config.isStageActive(i)) {
				mask |= 1L << i;
			}
		}
		return mask;
	}

	/**
	 * {@link MassCalculator#calculateMotor(SimulationStatus)}, reused while its inputs are
	 * unchanged.
	 * <p>
	 * MassCalculation reads, apart from the configuration (tree, properties, motor
	 * configurations, active stages: the same key as the structure mass), only the total mass
	 * and CM of each active mount's motor at its motor time, which it takes from the first
	 * active motor cluster state with that motor (or, for a mount without such a state, at
	 * the simulation time itself). So the key holds, per active state in order, the state, its
	 * motor and the exact {@link Motor#getTotalMass} and {@link Motor#getCMx} at
	 * {@link MotorClusterState#getMotorTime}; and the exact simulation time only when some
	 * active mount has no state. The motor mass therefore is computed once for the second
	 * and third RK4 stages (both at t + dt/2), and once for the whole coast after burnout or
	 * the wait before ignition, where the motor values no longer change.
	 */
	private RigidBody motorMassOf(SimulationStatus status) {
		FlightConfiguration config = status.getConfiguration();
		ModID rocketModID = config.getRocket().getModID();
		long activeStages = activeStageMask(config);
		double time = status.getSimulationTime();
		Collection<MotorClusterState> activeMotors = status.getActiveMotors();
		int n = activeMotors.size();

		boolean sameStructure = config == motorMassConfig && rocketModID == motorMassRocketModID
				&& activeStages == motorMassActiveStages && activeStages != UNCACHEABLE_STAGES
				&& n == motorMassStates.length;
		if (sameStructure) {
			int i = 0;
			for (MotorClusterState state : activeMotors) {
				if (state != motorMassStates[i] || state.getMotor() != motorMassMotors[i]) {
					sameStructure = false;
					break;
				}
				i++;
			}
		}
		if (!sameStructure) {
			motorMassConfig = config;
			motorMassRocketModID = rocketModID;
			motorMassActiveStages = activeStages;
			motorMassStates = new MotorClusterState[n];
			motorMassMotors = new Motor[n];
			motorMassValues = new long[2 * n];
			int i = 0;
			for (MotorClusterState state : activeMotors) {
				motorMassStates[i] = state;
				motorMassMotors[i] = state.getMotor();
				i++;
			}
			motorMassTimeDependent = !everyActiveMountHasState(config, motorMassMotors);
			motorMassCached = null;
		}

		// Motor values at the motor times, compared with the cached ones as they are filled in
		boolean hit = motorMassCached != null && (!motorMassTimeDependent
				|| Double.doubleToRawLongBits(time) == Double.doubleToRawLongBits(motorMassTime));
		for (int i = 0; i < n; i++) {
			MotorClusterState state = motorMassStates[i];
			double motorTime = state.getMotorTime(time);
			long mass = Double.doubleToRawLongBits(state.getMotor().getTotalMass(motorTime));
			long cmx = Double.doubleToRawLongBits(state.getMotor().getCMx(motorTime));
			if (mass != motorMassValues[2 * i] || cmx != motorMassValues[2 * i + 1]) {
				hit = false;
				motorMassValues[2 * i] = mass;
				motorMassValues[2 * i + 1] = cmx;
			}
		}
		if (hit) {
			return motorMassCached;
		}

		RigidBody motorMass = MassCalculator.calculateMotor(status);
		motorMassTime = time;
		motorMassCached = motorMass;
		return motorMass;
	}

	/**
	 * Whether every motor mount MassCalculation takes motor data from (active, with a motor
	 * in this configuration) finds an active motor cluster state of its motor; one that
	 * does not is evaluated at the simulation time itself.
	 */
	private static boolean everyActiveMountHasState(FlightConfiguration config, Motor[] stateMotors) {
		for (RocketComponent c : config.getRocket()) {
			if (!c.isMotorMount() || !config.isComponentActive(c)) {
				continue;
			}
			MotorConfiguration motorConfig = ((MotorMount) c).getMotorConfig(config.getId());
			if (motorConfig.isEmpty()) {
				continue;
			}
			Motor motor = motorConfig.getMotor();
			boolean found = false;
			for (Motor m : stateMotors) {
				if (m == motor) {
					found = true;
					break;
				}
			}
			if (!found) {
				return false;
			}
		}
		return true;
	}

	// Key and value of the motor mass cache (see motorMassOf)
	private FlightConfiguration motorMassConfig;
	private ModID motorMassRocketModID;
	private long motorMassActiveStages;
	private MotorClusterState[] motorMassStates = new MotorClusterState[0];
	private Motor[] motorMassMotors = new Motor[0];
	/** Per state: raw bits of the motor's total mass and CM x at its motor time */
	private long[] motorMassValues = new long[0];
	private boolean motorMassTimeDependent;
	private double motorMassTime;
	private RigidBody motorMassCached;

	// Key and value of the structure mass cache (see structureMassOf)
	private FlightConfiguration structureMassConfig;
	private ModID structureMassRocketModID;
	private long structureMassActiveStages;
	private RigidBody structureMassCached;

	protected RigidBody calculateMotorMass(SimulationStatus status) throws SimulationException {
		RigidBody motorMass;

		// Call pre-listener
		motorMass = SimulationListenerHelper.firePreMassCalculation(status);
		if (motorMass != null) {
			return motorMass;
		}

		motorMass = motorMassOf(status);


		// Call post-listener
		motorMass = SimulationListenerHelper.firePostMassCalculation(status, motorMass);

		checkNaN(motorMass.getCenterOfMass(), "motorMass.getCenterOfMass()");
		checkNaN(motorMass.getLongitudinalInertia(), "motorMass.getLongitudinalInertia()");
		checkNaN(motorMass.getRotationalInertia(), "motorMass.getRotationalInertia()");

		return motorMass;
	}

	/**
	 * Check that the provided value is not NaN.
	 *
	 * @param d the double value to check.
	 * @throws BugException if the value is NaN.
	 */
	protected void checkNaN(double d, String var) {
		if (Double.isNaN(d)) {
			throw new BugException("Simulation resulted in not-a-number (NaN) value for " + var + ", please report a bug.");
		}
	}

	/**
	 * Check that the provided coordinate is not NaN.
	 *
	 * @param c the coordinate value to check.
	 * @throws BugException if the value is NaN.
	 */
	protected void checkNaN(CoordinateIF c, String var) {
		if (c.isNaN()) {
			throw new BugException("Simulation resulted in not-a-number (NaN) value for " + var + ", please report a bug, c=" + c);
		}
	}


	/**
	 * Check that the provided quaternion is not NaN.
	 *
	 * @param q the quaternion value to check.
	 * @throws BugException if the value is NaN.
	 */
	protected void checkNaN(Quaternion q, String var) {
		if (q.isNaN()) {
			throw new BugException("Simulation resulted in not-a-number (NaN) value for " + var + ", please report a bug, q=" + q);
		}
	}

	/**
	 * Set status and store to values consistent with sitting on the ground
	 *
	 */
	protected void landedValues(SimulationStatus status, DataStore store) throws SimulationException {
		store.timeStep = Double.NaN;

		// get flight conditions
		calculateFlightConditions(status, store);
		FlightConditions flightConditions = store.flightConditions;
		flightConditions.setAOA(Double.NaN);
		flightConditions.setRollRate(0);
		flightConditions.setPitchRate(0);
		flightConditions.setYawRate(0);

		// note most of our forces don't end up getting set, so they're all NaN.
		AerodynamicForces forces = new AerodynamicForces();
		forces.setCD(Double.NaN);
		forces.setCDaxial(Double.NaN);
		forces.setFrictionCD(Double.NaN);
		forces.setPressureCD(Double.NaN);
		forces.setBaseCD(Double.NaN);
		// Unset rather than a zero damping derivative
		forces.setCmq(Double.NaN);
		forces.setCmAlphaDot(Double.NaN);
		forces.setCyPa(Double.NaN);
		store.forces = forces;

		RigidBody structureMassData = calculateStructureMass(status);
		store.motorMass = calculateMotorMass(status);
		store.rocketMass = structureMassData.add(store.motorMass);
		store.gravity = modelGravity(status);
		store.thrustForce = 0.0;
		store.dragForce = 0.0;
		store.coriolisAcceleration = Coordinate.ZERO;

		store.accelerationData = new AccelerationData(Coordinate.ZERO, Coordinate.ZERO, null, null,
				new Quaternion());

		status.setRocketPosition(new Coordinate(status.getRocketPosition().getX(), status.getRocketPosition().getY(), 0));
		status.setRocketVelocity(Coordinate.ZERO);
	}

	/**
	 * Thrust, as a fraction of the summed maximum thrust of the burning core motors,
	 * at which the jet counts as fully present for the power-on base drag. Below it the
	 * thrust level ramps smoothly to 0, which covers the tail-off; ThrustCurveMotor ends
	 * the burn at 5 % of the maximum thrust.
	 */
	static final double FULL_JET_THRUST_FRACTION = 0.15;

	/**
	 * Populate FlightConditions with thrust level and nozzle area ratio so
	 * that the drag calculator can apply power-on base drag reduction to the
	 * aft-most core base. Only motors mounted in the core (not in a radial pod or
	 * parallel booster) count, since only their jets fill that base.
	 * <ul>
	 * <li>thrust level: smoothstep(T / (FULL_JET_THRUST_FRACTION * T_max)) of the burning core
	 * 	motors, so it is 1 whenever the jet is present (including below-average parts of the burn)
	 * 	and ramps to 0 only over the tail-off</li>
	 * <li>nozzle area ratio: total nozzle exit area of the burning core motors / aft base area of
	 * 	the aft-most core body component of the active stages; NaN if any burning core motor's
	 * 	nozzle exit diameter is unknown (only the RASAero import provides it)</li>
	 * </ul>
	 */
	protected static void populateThrustState(SimulationStatus status, DataStore store) {
		double thrust = 0;
		double maxThrust = 0;
		double nozzleArea = 0;
		for (MotorClusterState mcs : status.getActiveMotors()) {
			double motorThrust = mcs.getThrust(status.getSimulationTime());
			if (motorThrust <= 0 || !isCoreMount(mcs)) {
				continue;
			}
			thrust += motorThrust;
			maxThrust += mcs.getMotorCount() * mcs.getMotor().getMaxThrustEstimate();
			nozzleArea += mcs.getMotorCount() * nozzleExitArea(status, mcs);
		}

		if (thrust <= 0 || !(maxThrust > 0)) {
			store.flightConditions.setThrustLevel(0);
			store.flightConditions.setNozzleAreaRatio(Double.NaN);
			return;
		}
		double t = MathUtil.clamp(thrust / (FULL_JET_THRUST_FRACTION * maxThrust), 0.0, 1.0);
		store.flightConditions.setThrustLevel(t * t * (3.0 - 2.0 * t));

		double baseArea = aftBaseArea(status.getConfiguration());
		if (Double.isNaN(nozzleArea) || !(baseArea > 0)) {
			store.flightConditions.setNozzleAreaRatio(Double.NaN);
		} else {
			store.flightConditions.setNozzleAreaRatio(Math.min(nozzleArea / baseArea, 1.0));
		}
	}

	/**
	 * @return whether the motor's mount is part of the core: no ancestor is a parallel stage or
	 * 	pod set, other than one placed on the rocket axis
	 */
	static boolean isCoreMount(MotorClusterState motorState) {
		if (!(motorState.getMount() instanceof RocketComponent mount)) {
			return true;
		}
		for (RocketComponent c = mount.getParent(); c != null; c = c.getParent()) {
			if (c instanceof ParallelStage || c instanceof PodSet) {
				for (CoordinateIF loc : c.getComponentLocations()) {
					if (Math.hypot(loc.getY(), loc.getZ()) > 1e-6) {
						return false;
					}
				}
			}
		}
		return true;
	}

	/**
	 * @return the aft base area of the aft-most body component of the active stages, or 0 if none
	 */
	private static double aftBaseArea(FlightConfiguration configuration) {
		double aftRadius = 0;
		double aftEnd = Double.NEGATIVE_INFINITY;
		for (RocketComponent component : configuration.getCoreComponents()) {
			if (!(component instanceof SymmetricComponent symmetric)) {
				continue;
			}
			double end = component.getComponentLocations()[0].getX() + component.getLength();
			if (end >= aftEnd) {
				aftEnd = end;
				aftRadius = symmetric.getAftRadius();
			}
		}
		return Math.PI * MathUtil.pow2(aftRadius);
	}

	/**
	 * Sea-level standard pressure (U.S. Standard Atmosphere 1976), the thrust-curve reference pressure
	 * with {@link AblationConfig#thrustCurveSeaLevelReference}. A thrust curve is a static test at the
	 * test site's ambient pressure, which motor files do not record. RASAero II treats every curve as
	 * a sea-level curve ("RASAero II assumes the thrust curve in the rasp.eng file is a sea level
	 * thrust curve", RASAero II Users Manual, p. 93), and some ratings say so (Arcas 25-KS-325, DTIC
	 * AD-235341 p. 6: "at sea level").
	 */
	public static final double THRUST_CURVE_REFERENCE_PRESSURE = 101325.0;

	/**
	 * Calculate the thrust produced by the motors in the current configuration, at the current
	 * simulation time, allowing listeners to override. Shared by the RK4 and RK6 steppers, so both
	 * apply the same pressure-thrust correction.
	 * TODO: HIGH:  This method does not take into account any moments generated by off-center motors.
	 *
	 * @param status	the current simulation status.
	 * @param store		the simulation calculation DataStore (contains acceleration, atmosphere)
	 * @return			the thrust at the current time.
	 */
	protected double calculateThrust(SimulationStatus status, DataStore store) throws SimulationException {
		double thrust;

		// Pre-listeners
		thrust = SimulationListenerHelper.firePreThrustCalculation(status);
		if (!Double.isNaN(thrust)) {
			return thrust;
		}

		thrust = 0;
		Collection<MotorClusterState> activeMotorList = status.getActiveMotors();
		for (MotorClusterState currentMotorState : activeMotorList) {
			double motorThrust = currentMotorState.getThrust(status.getSimulationTime());
			thrust += motorThrust;
			thrust += pressureThrustCorrection(status, store, currentMotorState, motorThrust);
		}

		// Post-listeners
		thrust = SimulationListenerHelper.firePostThrustCalculation(status, thrust);

		checkNaN(thrust, "thrust");

		return thrust;
	}

	/**
	 * Pressure-thrust correction of a motor cluster: (p_ref - p_amb) * A_e for every nozzle.
	 * The thrust F = mdot*v_e + (p_e - p_amb)*A_e (Sutton & Biblarz, Rocket Propulsion Elements,
	 * 9th ed., Eq. 2-14) grows as the ambient pressure falls; a thrust curve already holds the
	 * pressure thrust at its reference pressure p_ref, {@link #thrustCurveReferencePressure}. It is
	 * applied only when the nozzle exit diameter is known (RASAero import, or set in the options).
	 */
	static double pressureThrustCorrection(SimulationStatus status, DataStore store,
			MotorClusterState motorState, double motorThrust) {
		if (motorThrust <= 0.0 || store.flightConditions == null || store.flightConditions.getAtmosphericConditions() == null) {
			return 0.0;
		}
		if (!(motorState.getMotor() instanceof ThrustCurveMotor)) {
			return 0.0;
		}
		double nozzleArea = nozzleExitArea(status, motorState);
		if (Double.isNaN(nozzleArea)) {
			return 0.0;
		}
		double ambientPressure = store.flightConditions.getAtmosphericConditions().getPressure();
		double pressureDelta = thrustCurveReferencePressure(status) - ambientPressure;
		// Same instance count as the thrust (MotorClusterState.getThrust), including pods
		return motorState.getMotorCount() * pressureDelta * nozzleArea;
	}

	/**
	 * @return the ambient pressure a thrust curve applies at unchanged: the launch-site pressure of the
	 * 	simulation's atmospheric model (the curve is assumed to apply unchanged where the rocket is
	 * 	launched; this under-corrects a sea-level curve flown from a high site by (p_SL - p_site) A_e),
	 * 	or with {@link AblationConfig#thrustCurveSeaLevelReference} {@link #THRUST_CURVE_REFERENCE_PRESSURE}
	 */
	static double thrustCurveReferencePressure(SimulationStatus status) {
		if (AblationConfig.thrustCurveSeaLevelReference) {
			return THRUST_CURVE_REFERENCE_PRESSURE;
		}
		SimulationConditions conditions = status.getSimulationConditions();
		return conditions.getAtmosphericModel().getConditions(conditions.getLaunchSite().getAltitude()).getPressure();
	}

	/**
	 * @return the exit area of one nozzle of the motor cluster, or NaN if its exit diameter is unknown
	 */
	protected static double nozzleExitArea(SimulationStatus status, MotorClusterState motorState) {
		if (!(motorState.getMount() instanceof RocketComponent mountComponent)) {
			return Double.NaN;
		}
		int stageNumber = mountComponent.getStageNumber();
		double nozzleDiameter = status.getSimulationConditions().getNozzleExitDiameterForStage(stageNumber);
		if (Double.isNaN(nozzleDiameter) || !(nozzleDiameter > 0.0)) {
			return Double.NaN;
		}
		return Math.PI * MathUtil.pow2(nozzleDiameter / 2.0);
	}

	/**
	 * Largest product of the damping decay rate and the time step, lambda * dt, at which the
	 * linear pitch/yaw damping is integrated as is. Explicit RK4 is stable for a pure decay up
	 * to lambda * dt = 2.785 and RK6 beyond that; at 1 the RK4 amplification factor (0.375)
	 * still matches the exact decay exp(-1) = 0.368 to 2 %.
	 */
	static final double DAMPING_STEP_LIMIT = 1.0;

	/**
	 * @return the smallest time step the flight steppers take, 1/20 of the configured step
	 */
	protected static double minimumTimeStep(SimulationStatus status) {
		return status.getSimulationConditions().getTimeStep() / 20;
	}

	/**
	 * Rate at which the applied linear pitch/yaw damping decays the lateral angular rate:
	 * I dw/dt = (Cmq + Cm_alpha-dot) q_dyn S d (d / 2V) w, so lambda = |Cmq + Cm_alpha-dot|
	 * q_dyn S d^2 / (2 V I_long).
	 *
	 * @return the decay rate in 1/s, or 0 if no linear damping derivative is applied
	 */
	static double dampingDecayRate(AerodynamicForces forces, FlightConditions conditions, double dynP,
			double longitudinalInertia) {
		double derivative = forces.getPitchDampingDerivative();
		double velocity = conditions.getVelocity();
		if (!BarrowmanStabilityCalculator.isLinearDampingDefined(derivative) || !(velocity > MathUtil.EPSILON)
				|| !(longitudinalInertia > 0) || !Double.isFinite(forces.getPitchDampingMoment())) {
			return 0;
		}
		double refLength = conditions.getRefLength();
		return -derivative * dynP * conditions.getRefArea() * refLength * refLength
				/ (2.0 * velocity * longitudinalInertia);
	}

	/**
	 * @return the rate at which the gyroscopic term rotates the pitch and yaw rates,
	 * 	|(I_roll - I_long)/I_long * omega_z|, in rad/s
	 */
	static double gyroscopicPrecessionRate(DataStore store) {
		if (store.rocketMass == null || store.flightConditions == null) {
			return 0;
		}
		double Ilong = store.rocketMass.getLongitudinalInertia();
		if (!(Ilong > 0)) {
			return 0;
		}
		double Iroll = store.rocketMass.getRotationalInertia();
		return Math.abs((Iroll - Ilong) / Ilong * store.flightConditions.getRollRate());
	}

	/**
	 * @return the time step limit set by the rotational dynamics: the linear damping decay
	 * 	({@link #DAMPING_STEP_LIMIT}) and the gyroscopic precession of the pitch and yaw rates
	 * 	(at most the given angle per step)
	 */
	static double rotationalTimeStepLimit(DataStore store, double maxPrecessionAngle) {
		double limit = Double.MAX_VALUE;
		if (store.dampingDecayRate > 0) {
			limit = DAMPING_STEP_LIMIT / store.dampingDecayRate;
		}
		double precession = gyroscopicPrecessionRate(store);
		if (precession > 0) {
			limit = Math.min(limit, maxPrecessionAngle / precession);
		}
		return limit;
	}

	/**
	 * Magnus side force (N) of the spinning rocket: Cy_p_alpha * (p d / 2V) * sin(alpha) * q_dyn S,
	 * zero without spin.
	 */
	static double magnusSideForce(AerodynamicForces forces, FlightConditions conditions, double dynP) {
		double velocity = conditions.getVelocity();
		if (!(velocity > 0.01) || Double.isNaN(forces.getCyPa())) {
			return 0;
		}
		double pHat = conditions.getRollRate() * conditions.getRefLength() / (2.0 * velocity);
		return forces.getCyPa() * pHat * Math.sin(conditions.getAOA()) * dynP * conditions.getRefArea();
	}

	/**
	 * Angular acceleration of the rocket in flight, in the wind-aligned rocket frame (rotate by
	 * {@link DataStore#thetaRotation} and the orientation to obtain world coordinates). It applies
	 * the aerodynamic moments about the CG, the Magnus yaw moment and Euler's equations for a body
	 * with I_x = I_y = I_long, I_z = I_roll.
	 * <p>
	 * Linear pitch/yaw damping stiffer than the smallest time step can resolve (light separated
	 * stages with large fins) is reduced to the strongest decay that step integrates stably,
	 * lambda * dt_min = {@link #DAMPING_STEP_LIMIT}: the rate is still removed within a few steps
	 * instead of being overshot. Above that bound the step size itself is limited
	 * ({@link #rotationalTimeStepLimit}), so the damping is applied unchanged.
	 */
	MutableCoordinate computeFlightAngularAcceleration(SimulationStatus status, DataStore store, double dynP) {
		AerodynamicForces forces = store.forces;
		FlightConditions conditions = store.flightConditions;
		double refArea = conditions.getRefArea();
		double refLength = conditions.getRefLength();
		double Ilong = store.rocketMass.getLongitudinalInertia();
		double Iroll = store.rocketMass.getRotationalInertia();

		// Shift moments to CG
		double Cm = forces.getCm() - forces.getCN() * store.rocketMass.getCM().getX() / refLength;
		double Cyaw = forces.getCyaw() - forces.getCside() * store.rocketMass.getCM().getX() / refLength;

		// The aerodynamic calculator has already applied the damping moments to Cm (-pitch) and
		// Cyaw (+yaw); give back the part that exceeds the stable decay of the smallest step.
		store.dampingDecayRate = dampingDecayRate(forces, conditions, dynP, Ilong);
		store.dampingScale = 1.0;
		double maxDecayRate = DAMPING_STEP_LIMIT / minimumTimeStep(status);
		if (store.dampingDecayRate > maxDecayRate) {
			store.dampingScale = maxDecayRate / store.dampingDecayRate;
			double removed = 1.0 - store.dampingScale;
			Cm += removed * forces.getPitchDampingMoment();
			Cyaw -= removed * forces.getYawDampingMoment();
		}

		// Magnus yaw moment: Cn_p_alpha applied with the non-dimensional roll rate
		double velocity = conditions.getVelocity();
		if (velocity > 0.01 && !Double.isNaN(forces.getCnPa())) {
			double pHat = conditions.getRollRate() * refLength / (2.0 * velocity);
			Cyaw += forces.getCnPa() * pHat * Math.sin(conditions.getAOA());
		}

		double momX = -Cyaw * dynP * refArea * refLength;
		double momY = Cm * dynP * refArea * refLength;
		double momZ = forces.getCroll() * dynP * refArea * refLength;

		// Euler's equations: subtract the gyroscopic term omega x (I omega) (Goldstein, Classical
		// Mechanics, 3rd ed., Sec. 5.6). It makes the pitch and yaw rates precess at
		// (I_roll - I_long)/I_long * omega_z; the time step is bounded by that rate. It applies at
		// every dynamic pressure: with the linear pitch/yaw damping and the roll damping the
		// aerodynamic moments damp a spinning body in descent as well.
		CoordinateIF rvWorld = status.getRocketRotationVelocity();
		MutableCoordinate rotVelBody = new MutableCoordinate(rvWorld.getX(), rvWorld.getY(), rvWorld.getZ());
		status.getRocketOrientationQuaternion().invRotateInPlace(rotVelBody);
		store.thetaRotation.invRotateZInPlace(rotVelBody);

		double wx = rotVelBody.getX();  // yaw rate (body)
		double wy = rotVelBody.getY();  // pitch rate (body)
		double wz = rotVelBody.getZ();  // roll rate (body)
		double Iwx = Ilong * wx;
		double Iwy = Ilong * wy;
		double Iwz = Iroll * wz;

		momX -= wy * Iwz - wz * Iwy;
		momY -= wz * Iwx - wx * Iwz;
		momZ -= wx * Iwy - wy * Iwx;

		return new MutableCoordinate(momX / Ilong, momY / Ilong, momZ / Iroll);
	}

	/*
	 * The DataStore holds calculated data to be used in computing a simulation step.
	 * It is saved to the FlightDataBranch at the beginning of the time step, and one
	 * extra time following the final simulation step so we have a full set of data for
	 * the final step.

	 * Note that it's a little shady to save this data only at the start of an RK4SimulationStepper
	 * step, since the contents change over the course of a step.
	 */
	protected static class DataStore {

		public double timeStep = Double.NaN;

		public AccelerationData accelerationData;

		public FlightConditions flightConditions;

		public RigidBody rocketMass;

		public RigidBody motorMass;

		public CoordinateIF coriolisAcceleration;

		public CoordinateIF launchRodDirection = null;

		// set by calculateFlightConditions and calculateAcceleration:
		public AerodynamicForces forces;
		public CoordinateIF windVelocity = new Coordinate(Double.NaN, Double.NaN, Double.NaN);
		public double gravity = Double.NaN;
		public double thrustForce = Double.NaN;
		public double dragForce = Double.NaN;
		public double lateralPitchRate = Double.NaN;

		/** Decay rate of the linear pitch/yaw damping at the last evaluation, 1/s (0 if none) */
		public double dampingDecayRate = 0;
		/** Fraction of the pitch/yaw damping moments applied at the last evaluation */
		public double dampingScale = 1.0;

		public Rotation2D thetaRotation;

		void storeData(SimulationStatus status) {

			FlightDataBranch dataBranch = status.getFlightDataBranch();

			dataBranch.setValue(FlightDataType.TYPE_THRUST_FORCE, thrustForce);
			dataBranch.setValue(FlightDataType.TYPE_GRAVITY, gravity);
			dataBranch.setValue(FlightDataType.TYPE_DRAG_FORCE, dragForce);

			dataBranch.setValue(FlightDataType.TYPE_WIND_VELOCITY, windVelocity.length());
			dataBranch.setValue(FlightDataType.TYPE_WIND_DIRECTION, getWindDirection(windVelocity));
			dataBranch.setValue(FlightDataType.TYPE_TIME_STEP, timeStep);

			if (null != coriolisAcceleration) {
				dataBranch.setValue(FlightDataType.TYPE_CORIOLIS_ACCELERATION, coriolisAcceleration.length());
			}

			if (null != accelerationData) {
				dataBranch.setValue(FlightDataType.TYPE_ACCELERATION_XY,
						MathUtil.hypot(accelerationData.getLinearAccelerationWC().getX(), accelerationData.getLinearAccelerationWC().getY()));

				dataBranch.setValue(FlightDataType.TYPE_ACCELERATION_TOTAL, accelerationData.getLinearAccelerationWC().length());
				dataBranch.setValue(FlightDataType.TYPE_ACCELERATION_Z, accelerationData.getLinearAccelerationWC().getZ());
				dataBranch.setValue(FlightDataType.TYPE_ACCELERATION_X, accelerationData.getLinearAccelerationWC().getX());
				dataBranch.setValue(FlightDataType.TYPE_ACCELERATION_Y, accelerationData.getLinearAccelerationWC().getY());

				dataBranch.setValue(FlightDataType.TYPE_ACCELERATION_BODYZ, accelerationData.getLinearAccelerationRC().getZ());
				dataBranch.setValue(FlightDataType.TYPE_ACCELERATION_BODYX, accelerationData.getLinearAccelerationRC().getX());
				dataBranch.setValue(FlightDataType.TYPE_ACCELERATION_BODYY, accelerationData.getLinearAccelerationRC().getY());
			}

			if (null != rocketMass) {
				double weight = rocketMass.getMass() * gravity;
				dataBranch.setValue(FlightDataType.TYPE_THRUST_WEIGHT_RATIO, thrustForce / weight);
				dataBranch.setValue(FlightDataType.TYPE_CG_LOCATION, rocketMass.getCM().getX());
				dataBranch.setValue(FlightDataType.TYPE_MASS, rocketMass.getMass());
				dataBranch.setValue(FlightDataType.TYPE_LONGITUDINAL_INERTIA, rocketMass.getLongitudinalInertia());
				dataBranch.setValue(FlightDataType.TYPE_ROTATIONAL_INERTIA, rocketMass.getRotationalInertia());
			}

			if (null != motorMass) {
				dataBranch.setValue(FlightDataType.TYPE_MOTOR_MASS, motorMass.getMass());
			}

			if (null != flightConditions) {
				double Re = (flightConditions.getVelocity() *
						status.getConfiguration().getLengthAerodynamic() /
						flightConditions.getAtmosphericConditions().getKinematicViscosity());
				dataBranch.setValue(FlightDataType.TYPE_REYNOLDS_NUMBER, Re);
				dataBranch.setValue(FlightDataType.TYPE_MACH_NUMBER, flightConditions.getMach());
				dataBranch.setValue(FlightDataType.TYPE_REFERENCE_LENGTH, flightConditions.getRefLength());
				dataBranch.setValue(FlightDataType.TYPE_REFERENCE_AREA, flightConditions.getRefArea());

				dataBranch.setValue(FlightDataType.TYPE_PITCH_RATE, flightConditions.getPitchRate());
				dataBranch.setValue(FlightDataType.TYPE_YAW_RATE, flightConditions.getYawRate());
				dataBranch.setValue(FlightDataType.TYPE_ROLL_RATE, flightConditions.getRollRate());

				dataBranch.setValue(FlightDataType.TYPE_AOA, flightConditions.getAOA());
				dataBranch.setValue(FlightDataType.TYPE_AIR_TEMPERATURE,
						flightConditions.getAtmosphericConditions().getTemperature());
				dataBranch.setValue(FlightDataType.TYPE_AIR_PRESSURE,
						flightConditions.getAtmosphericConditions().getPressure());
				dataBranch.setValue(FlightDataType.TYPE_AIR_DENSITY,
						flightConditions.getAtmosphericConditions().getDensity());
				dataBranch.setValue(FlightDataType.TYPE_SPEED_OF_SOUND,
						flightConditions.getAtmosphericConditions().getMachSpeed());

				// Stagnation temperature: T0 = T * (1 + (gamma-1)/2 * M^2)
				// Using gamma = 1.4 for air: (gamma-1)/2 = 0.2
				double mach = flightConditions.getMach();
				double T = flightConditions.getAtmosphericConditions().getTemperature();
				double T0 = T * (1.0 + 0.2 * mach * mach);
				dataBranch.setValue(FlightDataType.TYPE_STAGNATION_TEMPERATURE, T0);
			}

			DampingMomentComponents dampingMoment = computeDampingMomentCoefficientComponents(status, dataBranch);
			dataBranch.setValue(FlightDataType.TYPE_DAMPING_MOMENT_COEFF, dampingMoment.total);
			dataBranch.setValue(FlightDataType.TYPE_DAMPING_MOMENT_COEFF_AERODYNAMIC, dampingMoment.aerodynamic);
			dataBranch.setValue(FlightDataType.TYPE_DAMPING_MOMENT_COEFF_PROPULSIVE, dampingMoment.propulsive);

			double correctiveMomentCoefficient = computeCorrectiveMomentCoefficient(status);
			dataBranch.setValue(FlightDataType.TYPE_CORRECTIVE_MOMENT_COEFF, correctiveMomentCoefficient);

			dataBranch.setValue(FlightDataType.TYPE_DAMPING_RATIO,
					computeDampingRatio(status, dampingMoment.total, correctiveMomentCoefficient));
			double naturalFrequencyRadPerSec = computeNaturalFrequency(status, correctiveMomentCoefficient);
			dataBranch.setValue(FlightDataType.TYPE_NATURAL_FREQUENCY, naturalFrequencyRadPerSec);
			// Natural pitch frequency in Hz (cycles per second)
			dataBranch.setValue(FlightDataType.TYPE_NATURAL_PITCH_FREQUENCY,
					Double.isNaN(naturalFrequencyRadPerSec) ? Double.NaN : naturalFrequencyRadPerSec / (2.0 * Math.PI));

			if (null != forces) {
				dataBranch.setValue(FlightDataType.TYPE_DRAG_COEFF, forces.getCD());
				dataBranch.setValue(FlightDataType.TYPE_AXIAL_DRAG_COEFF, forces.getCDaxial());
				dataBranch.setValue(FlightDataType.TYPE_FRICTION_DRAG_COEFF, forces.getFrictionCD());
				dataBranch.setValue(FlightDataType.TYPE_PRESSURE_DRAG_COEFF, forces.getPressureCD());
				dataBranch.setValue(FlightDataType.TYPE_BASE_DRAG_COEFF, forces.getBaseCD());
			}

			if (status.isLaunchRodCleared() && null != forces) {
				if (null != forces.getCP()) {
					dataBranch.setValue(FlightDataType.TYPE_CP_LOCATION, forces.getCP().getX());
					dataBranch.setValue(FlightDataType.TYPE_CNA, forces.getCP().getWeight());
				}
				dataBranch.setValue(FlightDataType.TYPE_NORMAL_FORCE_COEFF, forces.getCN());
				dataBranch.setValue(FlightDataType.TYPE_SIDE_FORCE_COEFF, forces.getCside());
				dataBranch.setValue(FlightDataType.TYPE_ROLL_MOMENT_COEFF, forces.getCroll());
				dataBranch.setValue(FlightDataType.TYPE_ROLL_FORCING_COEFF, forces.getCrollForce());
				dataBranch.setValue(FlightDataType.TYPE_ROLL_DAMPING_COEFF, forces.getCrollDamp());
				// The damping moments and the derivative as applied by the stepper (scaled where
				// the damping was too stiff for the smallest step); the derivative only where the
				// linear damping model applied it (NaN where the heuristic stood in)
				dataBranch.setValue(FlightDataType.TYPE_PITCH_DAMPING_MOMENT_COEFF,
						dampingScale * forces.getPitchDampingMoment());
				dataBranch.setValue(FlightDataType.TYPE_YAW_DAMPING_MOMENT_COEFF,
						dampingScale * forces.getYawDampingMoment());
				dataBranch.setValue(FlightDataType.TYPE_PITCH_DAMPING_DERIVATIVE,
						BarrowmanStabilityCalculator.isLinearDampingDefined(forces.getPitchDampingDerivative())
								? dampingScale * forces.getPitchDampingDerivative() : Double.NaN);
				dataBranch.setValue(FlightDataType.TYPE_MAGNUS_SIDE_FORCE, forces.getCyPa());

				if (null != rocketMass && null != flightConditions) {
					if (null != forces.getCP()) {
						dataBranch.setValue(FlightDataType.TYPE_STABILITY,
								(forces.getCP().getX() - rocketMass.getCM().getX()) / flightConditions.getRefLength());
					}
					dataBranch.setValue(FlightDataType.TYPE_PITCH_MOMENT_COEFF,
							forces.getCm() - forces.getCN() * rocketMass.getCM().getX() / flightConditions.getRefLength());
					dataBranch.setValue(FlightDataType.TYPE_YAW_MOMENT_COEFF,
							forces.getCyaw() - forces.getCside() * rocketMass.getCM().getX() / flightConditions.getRefLength());
				}
			}
		}

		/**
		 * Calculate the damping moment coefficient (Cdm).
		 * Note: despite the name, this quantity has units of angular momentum (e.g. N·m·s / kg·m²/s),
		 * and is intended for post-processing/analysis (mirrors the former example sim extension).
		 * See peak of flight issue 195, October 23, 2007 for more information about the calculation.
		 * <p>
		 * The aerodynamic and propulsive contributions are also stored separately as
		 * {@code FlightDataType.TYPE_DAMPING_MOMENT_COEFF_AERODYNAMIC} and
		 * {@code FlightDataType.TYPE_DAMPING_MOMENT_COEFF_PROPULSIVE}.
		 * <p>
		 * This is computed from:
		 * - a propulsive/jet damping part based on the time-derivative of motor mass, and
		 * - an aerodynamic part based on component-wise force analysis (CNa and Cp distance to CG).
		 *
		 * @param status     the simulation status
		 * @param dataBranch the flight data branch
		 * @return the damping moment coefficient, or NaN if it cannot be computed
		 */
		private DampingMomentComponents computeDampingMomentCoefficientComponents(SimulationStatus status,
																				  FlightDataBranch dataBranch) {
			if (flightConditions == null || rocketMass == null) {
				return DampingMomentComponents.nan();
			}

			if (!status.isLaunchRodCleared()) {
				return new DampingMomentComponents(0.0, 0.0, 0.0);
			}

			// Keep ground/landed values consistent with other aero-derived quantities that are not computed.
			// (When the rocket is on the ground, FlightConditions.AOA is set to NaN by landedValues().)
			if (Double.isNaN(flightConditions.getAOA())) {
				return DampingMomentComponents.nan();
			}

			double aerodynamic = computeAerodynamicDampingMomentCoefficient(status, dataBranch);
			double propulsive = computePropulsiveDampingMomentCoefficient(status, dataBranch);
			return new DampingMomentComponents(aerodynamic + propulsive, aerodynamic, propulsive);
		}

		/**
		 * Compute the aerodynamic part of the damping moment coefficient.
		 *
		 * @param status     the simulation status
		 * @param dataBranch the flight data branch
		 * @return the aerodynamic part of the damping moment coefficient
		 */
		private double computeAerodynamicDampingMomentCoefficient(SimulationStatus status, FlightDataBranch dataBranch) {
			double aerodynamicPart = 0;
			double cg = rocketMass.getCM().getX();
			AerodynamicCalculator aerocalc = status.getSimulationConditions().getAerodynamicCalculator();
			// Only the components' CNa and CP are used, so the drag pass is skipped
			Map<RocketComponent, AerodynamicForces> forceAnalysis = aerocalc.getNonAxialForceAnalysis(
					status.getConfiguration(), flightConditions, null);
			for (Map.Entry<RocketComponent, AerodynamicForces> entry : forceAnalysis.entrySet()) {
				RocketComponent comp = entry.getKey();
				if (comp == null || !comp.isAerodynamic()) {
					continue;
				}
				AerodynamicForces componentForces = entry.getValue();
				if (componentForces == null || componentForces.getCP() == null) {
					continue;
				}

				double cna = componentForces.getCP().getWeight();    // TODO: replace with getCNa() when available
				double z = componentForces.getCP().getX();            // Distance from rocket tip to component CP
				aerodynamicPart += cna * MathUtil.pow2(z - cg);
			}

			double v = flightConditions.getVelocity();
			double rho = flightConditions.getAtmosphericConditions().getDensity();
			double ar = flightConditions.getRefArea();
			aerodynamicPart = 0.5 * rho * v * ar * aerodynamicPart;

			return aerodynamicPart;
		}

		/**
		 * Compute the propulsive/jet part of the damping moment coefficient.
		 *
		 * @param status     the simulation status
		 * @param dataBranch the flight data branch
		 * @return the propulsive part of the damping moment coefficient
		 */
		private double computePropulsiveDampingMomentCoefficient(SimulationStatus status, FlightDataBranch dataBranch) {
			// mdot := d(motor mass)/dt, estimated using the last two stored points.
			// Avoids reaching into motor internals.
			double mdot = computeMotorMassDerivative(dataBranch);
			if (Double.isNaN(mdot)) {
				return 0;
			}

			double cg = rocketMass.getCM().getX();

			// Find the furthest-aft nozzle location in the current configuration, measured from the rocket tip.
			double nozzleDistance = 0;
			FlightConfiguration config = status.getConfiguration();
			for (MotorConfiguration inst : config.getActiveMotors()) {
				double x = inst.getX() + inst.getMotor().getLaunchCGx();
				if (x > nozzleDistance) {
					nozzleDistance = x;
				}
			}

			return mdot * MathUtil.pow2(nozzleDistance - cg);
		}

		/**
		 * Estimate the motor mass time-derivative using the last two points in the data branch.
		 * Returns NaN when insufficient history exists (e.g. at t=0), or when dt is invalid.
		 *
		 * @param dataBranch the flight data branch
		 * @return the motor mass time-derivative, or NaN if it cannot be computed
		 */
		private static double computeMotorMassDerivative(FlightDataBranch dataBranch) {
			List<Double> motorMass = dataBranch.get(FlightDataType.TYPE_MOTOR_MASS);
			List<Double> time = dataBranch.get(FlightDataType.TYPE_TIME);
			if (motorMass == null || time == null) {
				return Double.NaN;
			}

			// Check that we have enough samples
			int n = Math.min(motorMass.size(), time.size());
			if (n < 2) {
				return Double.NaN;
			}

			double dt = time.get(n - 1) - time.get(n - 2);
			if (!(dt > 0)) {
				return Double.NaN;
			}

			// This isn't as accurate as I would like
			// Using polynomial interpolator for derivative. Doesn't help much
			// double[] x = { time.get(len-5), time.get(len-4), time.get(len-3),
			// time.get(len-2), time.get(len-1) };
			// double[] y = { mpAll.get(len-5), mpAll.get(len-4), mpAll.get(len-3),
			// mpAll.get(len-2), mpAll.get(len-1) };
			// PolyInterpolator interp = new PolyInterpolator(x);
			// double[] coeff = interp.interpolator(y);
			// double dt = .01;
			// mdot = (interp.eval(x[4], coeff) - interp.eval(x[4]-dt, coeff))/dt;
			return (motorMass.get(n - 1) - motorMass.get(n - 2)) / dt;    // Note: peak of flight mentions gram/s, but we use kg/s
		}

		/**
		 * Calculate the corrective moment coefficient (Ccm).
		 * <p>
		 * Despite the name, this quantity has units of torque (N·m).
		 * See peak of flight issue 193, September 25, 2007 for more information about the calculation.
		 *
		 * @param status the simulation status
		 * @return Ccm, or NaN if it cannot be computed (e.g. on the ground/rail)
		 */
		private double computeCorrectiveMomentCoefficient(SimulationStatus status) {
			if (flightConditions == null || rocketMass == null || forces == null || forces.getCP() == null) {
				return Double.NaN;
			}

			if (!status.isLaunchRodCleared()) {
				return 0.0;
			}

			if (Double.isNaN(flightConditions.getAOA())) {
				return Double.NaN;
			}

			double rho = flightConditions.getAtmosphericConditions().getDensity();
			double v = flightConditions.getVelocity();
			double ar = flightConditions.getRefArea();

			double cna = forces.getCP().getWeight(); // TODO: replace with getCNa() when available
			double cp = forces.getCP().getX();
			double cg = rocketMass.getCM().getX();

			return 0.5 * rho * MathUtil.pow2(v) * ar * cna * (cp - cg);
		}

		/**
		 * Calculate the damping ratio (zeta), a dimensionless measure of stability.
		 * See peak of flight issue 197, November 20, 2007 for more information about the calculation.
		 * @param status the simulation status
		 * @param dampingMomentCoefficient    Cdm
		 * @param correctiveMomentCoefficient Ccm
		 * @return zeta, or NaN if it cannot be computed (e.g. missing inputs, unstable lever arm, zero inertia)
		 */
		private double computeDampingRatio(SimulationStatus status, double dampingMomentCoefficient, double correctiveMomentCoefficient) {
			if (rocketMass == null) {
				return Double.NaN;
			}

			if (!status.isLaunchRodCleared()) {
				return 0.0;
			}

			if (Double.isNaN(dampingMomentCoefficient) || Double.isNaN(correctiveMomentCoefficient)) {
				return Double.NaN;
			}

			double longitudinalInertia = rocketMass.getLongitudinalInertia();
			if (longitudinalInertia <= 0) {
				return Double.NaN;
			}

			// For a stable rocket Ccm > 0 (CP behind CG).  If the product is non-positive, zeta is undefined.
			double product = correctiveMomentCoefficient * longitudinalInertia;
			if (Double.isNaN(product) || product <= 0) {
				return Double.NaN;
			}

			double denominator = 2.0 * Math.sqrt(product);
			if (Double.isNaN(denominator) || denominator <= 0) {
				return Double.NaN;
			}

				return dampingMomentCoefficient / denominator;
			}

			/**
			 * Calculate the natural frequency (wn), i.e. how fast the rocket oscillates.
			 * See peak of flight issue 196, November 06, 2007 for more information about the calculation.
			 * @param correctiveMomentCoefficient Ccm
			 * @return wn (rad/s), or NaN if it cannot be computed
			 */
			private double computeNaturalFrequency(SimulationStatus status, double correctiveMomentCoefficient) {
				if (!status.isLaunchRodCleared()) {
					return 0.0;
				}

				if (rocketMass == null || Double.isNaN(correctiveMomentCoefficient)) {
					return Double.NaN;
				}

				double longitudinalInertia = rocketMass.getLongitudinalInertia();
				if (longitudinalInertia <= 0) {
					return Double.NaN;
				}

				double ratio = correctiveMomentCoefficient / longitudinalInertia;
				if (Double.isNaN(ratio) || ratio < 0) {
					return Double.NaN;
				}

				return Math.sqrt(ratio);
			}

		/**
		 * Calculate the wind direction in the horizontal (X-Y) plane
		 *
		 * @param windVector The wind vector as a Coordinate object
		 * @return The angle in radians, where 0 is North, Pi/2 is East, etc.
		 */
		private static double getWindDirection(CoordinateIF windVector) {
			// Math.atan2(y, x) returns the angle in radians measured counterclockwise from the positive x-axis
			// But we want the angle clockwise from North (positive y-axis)
			double angle = Math.atan2(windVector.getX(), windVector.getY());
			return MathUtil.reduce2Pi(angle);
		}

		/**
		 * Damping moment coefficient components.
		 *
		 * @param total       the total damping moment coefficient
		 * @param aerodynamic the aerodynamic component
		 * @param propulsive  the propulsive component
		 */
		private record DampingMomentComponents(double total, double aerodynamic, double propulsive) {
			private static final DampingMomentComponents NAN = new DampingMomentComponents(Double.NaN, Double.NaN, Double.NaN);

			private static DampingMomentComponents nan() {
				return NAN;
			}
		}
	}
}
