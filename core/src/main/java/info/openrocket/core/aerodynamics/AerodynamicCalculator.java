package info.openrocket.core.aerodynamics;

import java.util.Map;

import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.util.CoordinateIF;
import info.openrocket.core.util.Monitorable;

/**
 * An interface for performing aerodynamic calculations on rockets.
 * 
 * @author Sampo Niskanen <sampo.niskanen@iki.fi>
 */
public interface AerodynamicCalculator extends Monitorable {

	/**
	 * Get this aerodynamic calculator's maximum stall angle
	 *
	 * @return               stall angle (radians)
	 *             
	 */
	public double getStallAngle();
	 
	/**
	 * Calculate the CP of the specified configuration.
	 * 
	 * @param configuration the rocket configuration
	 * @param conditions    the flight conditions
	 * @param warnings      the set in which to place warnings, or <code>null</code>
	 * @return the CP position in absolute coordinates
	 */
	public CoordinateIF getCP(FlightConfiguration configuration, FlightConditions conditions, WarningSet warnings);

	/**
	 * Calculate the aerodynamic forces acting upon the rocket.
	 * 
	 * @param configuration the rocket configuration.
	 * @param conditions    the flight conditions.
	 * @param warnings      the set in which to place warnings, or
	 *                      <code>null</code>.
	 * @return the aerodynamic forces acting upon the rocket.
	 */
	public AerodynamicForces getAerodynamicForces(FlightConfiguration configuration,
			FlightConditions conditions, WarningSet warnings);

	/**
	 * Calculate the aerodynamic forces acting upon the rocket with a component
	 * analysis.
	 * 
	 * @param configuration the rocket configuration.
	 * @param conditions    the flight conditions.
	 * @param warnings      the set in which to place warnings, or
	 *                      <code>null</code>.
	 * @return a map from the rocket components to the aerodynamic force portions
	 *         that component
	 *         exerts. The map contains an value for the base rocket, which is the
	 *         total
	 *         aerodynamic forces.
	 */
	public Map<RocketComponent, AerodynamicForces> getForceAnalysis(FlightConfiguration configuration,
			FlightConditions conditions, WarningSet warnings);

	/**
	 * The component analysis of {@link #getForceAnalysis} for callers that only need the
	 * non-axial (normal force, CP and moment) part of each component's forces: the map holds
	 * the same components in the same order with the same non-axial values, and a NaN CP is
	 * replaced by zero as there, but the drag fields need not be computed.
	 * <p>
	 * The default returns {@link #getForceAnalysis}.
	 *
	 * @param configuration the rocket configuration.
	 * @param conditions    the flight conditions.
	 * @param warnings      the set in which to place warnings, or <code>null</code>.
	 * @return a map from the rocket components to their aerodynamic force portions, whose
	 *         drag fields may be unset.
	 */
	default Map<RocketComponent, AerodynamicForces> getNonAxialForceAnalysis(FlightConfiguration configuration,
			FlightConditions conditions, WarningSet warnings) {
		return getForceAnalysis(configuration, conditions, warnings);
	}

	/**
	 * Calculate the worst CP occurring for any lateral wind angle. The worst CP is
	 * returned and the theta angle
	 * that produces the worst CP is stored in the flight conditions.
	 * 
	 * @param configuration the rocket configuration.
	 * @param conditions    the flight conditions.
	 * @param warnings      the set in which to place warnings, or
	 *                      <code>null</code>.
	 * @return the worst (foremost) CP position for any lateral wind angle.
	 */
	public CoordinateIF getWorstCP(FlightConfiguration configuration, FlightConditions conditions,
								   WarningSet warnings);

	/**
	 * Return a new instance of this aerodynamic calculator type.
	 * 
	 * @return a new, independent instance of this aerodynamic calculator type
	 */
	public AerodynamicCalculator newInstance();

	/**
	 * Check component assembly for geometric problems and post any needed warnings
	 */
	public void checkGeometry(FlightConfiguration configuration, final RocketComponent component, WarningSet warnings);
}
