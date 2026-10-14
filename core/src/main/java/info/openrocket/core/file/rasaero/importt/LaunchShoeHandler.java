package info.openrocket.core.file.rasaero.importt;

import info.openrocket.core.file.rasaero.RASAeroCommonConstants;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.RailButton;

/**
 * Adds RASAero launch shoes to a body tube.
 * <p>
 * RASAero's launch-shoe input is the frontal area of one shoe (square inches); the drag is
 * computed for two shoes on the side of the rocket (RASAero II Users Manual pp.21-22).
 * OpenRocket has no launch-shoe component. The nearest one is the rail button, whose drag
 * model is a bluff protuberance on the body surface acting on its frontal area (height x
 * diameter) with boundary-layer immersion subsonically and a shock model supersonically,
 * which is the physics of a shoe too. So each shoe pair becomes a pair of un-notched rail
 * buttons with a square frontal outline, side = sqrt(area): the frontal area matches
 * RASAero's input exactly, and a square outline is the neutral choice for the height that
 * sets the boundary-layer immersion (RASAero does not ask for it). Placement copies the rail
 * guides. Mass is irrelevant for imported rockets, whose launch weight is overridden from the
 * CDX1 flight data.
 * <p>
 * The pair is named {@link RASAeroCommonConstants#LAUNCH_SHOE_COMPONENT_NAME} so the RASAero
 * exporter writes it back as {@code LaunchShoeArea} rather than as a rail guide.
 */
public abstract class LaunchShoeHandler {

	/**
	 * Add two launch shoes to the body tube.
	 *
	 * @param parent    the body tube to add the shoes to
	 * @param areaInch2 frontal area of one launch shoe, in square inches
	 * @return the rail button (two instances) standing in for the shoes
	 */
	public static RailButton addLaunchShoe(BodyTube parent, double areaInch2) {
		double sideInch = Math.sqrt(areaInch2);
		RailButton shoe = RailGuideHandler.addRailGuide(parent, sideInch, sideInch);
		shoe.setName(RASAeroCommonConstants.LAUNCH_SHOE_COMPONENT_NAME);
		return shoe;
	}

	/**
	 * Frontal area of one shoe, in square inches, as RASAero defines it.
	 *
	 * @param shoe a rail button created by {@link #addLaunchShoe}
	 * @return the frontal area (total height x outer diameter) in square inches
	 */
	public static double frontalAreaInch2(RailButton shoe) {
		return shoe.getTotalHeight() * shoe.getOuterDiameter()
				* RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH
				* RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH;
	}
}
