package info.openrocket.core.file.rasaero.importt;

import info.openrocket.core.file.rasaero.RASAeroCommonConstants;
import info.openrocket.core.file.simplesax.AbstractElementHandler;
import info.openrocket.core.file.simplesax.ElementHandler;
import info.openrocket.core.file.simplesax.PlainTextHandler;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.RailButton;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import org.xml.sax.SAXException;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;

/**
 * SAX handler for a RASAero {@code <Protuberance>} block on a body tube or fin can.
 * <p>
 * RASAero II offers three protuberance types (Users Manual pp.24-28): streamlined without base
 * drag, streamlined with base drag, and inclined flat plates at a plate angle (two angle
 * groups in the file). Each is entered as the total frontal area (square inches) of all such
 * protuberances on that tube.
 * <p>
 * OpenRocket has no generic protuberance component. Each non-zero group becomes one
 * un-notched rail button with a square frontal outline whose area equals the RASAero frontal
 * area, placed at mid-tube opposite the rail guides, and named after its type (and plate
 * angle) so the RASAero exporter can write it back. The rail-button drag model is a bluff-body
 * law, which suits a flat plate near 90 deg but overstates streamlined bumps (Hoerner: frontal
 * C_D roughly 0.1 without base, 0.3 with base, against about 1 for a bluff body) and ignores
 * the plate angle beyond the frontal area. The importer therefore warns. A type-aware drag
 * law is a job for the aerodynamics code, not the importer.
 */
public class ProtuberanceHandler extends AbstractElementHandler {

	private double noBaseArea;
	private double withBaseArea;
	private double plate1Angle;
	private double plate1Area;
	private double plate2Angle;
	private double plate2Area;

	@Override
	public ElementHandler openElement(String element, HashMap<String, String> attributes, WarningSet warnings)
			throws SAXException {
		return PlainTextHandler.INSTANCE;
	}

	@Override
	public void closeElement(String element, HashMap<String, String> attributes, String content, WarningSet warnings)
			throws SAXException {
		try {
			double value = Double.parseDouble(content);
			switch (element) {
				case RASAeroCommonConstants.PROTUBERANCE_STREAMLINED_NO_BASE_DRAG -> noBaseArea = value;
				case RASAeroCommonConstants.PROTUBERANCE_STREAMLINED_WITH_BASE_DRAG -> withBaseArea = value;
				case RASAeroCommonConstants.PROTUBERANCE_INCLINED_PLATE1_ANGLE -> plate1Angle = value;
				case RASAeroCommonConstants.PROTUBERANCE_INCLINED_PLATE1_AREA -> plate1Area = value;
				case RASAeroCommonConstants.PROTUBERANCE_INCLINED_PLATE2_ANGLE -> plate2Angle = value;
				case RASAeroCommonConstants.PROTUBERANCE_INCLINED_PLATE2_AREA -> plate2Area = value;
				default -> warnings.add("Unknown RASAero protuberance input " + element + ", ignoring.");
			}
		} catch (NumberFormatException nfe) {
			warnings.add("Could not convert " + element + " value of " + content + ".  It is expected to be a number.");
		}
	}

	/**
	 * Add the protuberances read so far to the body tube. Called by the body tube handler once
	 * the tube's own dimensions are known.
	 *
	 * @param parent   the body tube carrying the protuberances
	 * @param warnings the warning set to add the drag-model caveat to
	 * @return the rail buttons that were added (empty if every area was zero)
	 */
	public List<RailButton> addTo(BodyTube parent, WarningSet warnings) {
		List<RailButton> added = new ArrayList<>();
		if (noBaseArea > 0) {
			added.add(add(parent, noBaseArea, RASAeroCommonConstants.PROTUBERANCE_NO_BASE_COMPONENT_NAME));
		}
		if (withBaseArea > 0) {
			added.add(add(parent, withBaseArea, RASAeroCommonConstants.PROTUBERANCE_WITH_BASE_COMPONENT_NAME));
		}
		if (plate1Area > 0) {
			added.add(add(parent, plate1Area, plateName(plate1Angle)));
		}
		if (plate2Area > 0) {
			added.add(add(parent, plate2Area, plateName(plate2Angle)));
		}
		if (!added.isEmpty()) {
			warnings.add("RASAero protuberances on " + parent.getName() + " imported as rail buttons of equal"
					+ " frontal area; OpenRocket's bluff rail-button drag overstates streamlined protuberances"
					+ " and ignores the plate angle.");
		}
		return added;
	}

	/** Component name of an inclined-plate group, carrying the plate angle in degrees. */
	public static String plateName(double angleDeg) {
		return RASAeroCommonConstants.PROTUBERANCE_PLATE_COMPONENT_NAME_PREFIX
				+ formatAngle(angleDeg) + " deg";
	}

	/**
	 * Plate angle (degrees) encoded in an inclined-plate component name, or NaN if the name is
	 * not one written by {@link #plateName(double)}.
	 */
	public static double plateAngle(String name) {
		String prefix = RASAeroCommonConstants.PROTUBERANCE_PLATE_COMPONENT_NAME_PREFIX;
		if (name == null || !name.startsWith(prefix) || !name.endsWith(" deg")) {
			return Double.NaN;
		}
		try {
			return Double.parseDouble(name.substring(prefix.length(), name.length() - " deg".length()).trim());
		} catch (NumberFormatException e) {
			return Double.NaN;
		}
	}

	private static String formatAngle(double angleDeg) {
		if (angleDeg == Math.rint(angleDeg)) {
			return String.format(Locale.ROOT, "%d", (long) angleDeg);
		}
		return String.format(Locale.ROOT, "%s", angleDeg);
	}

	private static RailButton add(BodyTube parent, double areaInch2, String name) {
		double side = Math.sqrt(areaInch2) / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH;
		RailButton button = new RailButton();
		button.setOuterDiameter(side);
		button.setInnerDiameter(side);
		button.setTotalHeight(side);
		button.setBaseHeight(side / 2);
		button.setFlangeHeight(side / 2);
		button.setScrewHeight(0);
		button.setInstanceCount(1);
		button.setName(name);
		ColorHandler.applyRASAeroColor(button, null);
		parent.addChild(button);
		button.setAxialMethod(AxialMethod.MIDDLE);
		button.setAxialOffset(0);
		button.setAngleOffset(Math.PI);
		return button;
	}
}
