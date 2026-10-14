package info.openrocket.core.file.rasaero.importt;

import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.file.rasaero.RASAeroCommonConstants;
import info.openrocket.core.file.simplesax.AbstractElementHandler;
import info.openrocket.core.file.simplesax.ElementHandler;
import info.openrocket.core.file.simplesax.PlainTextHandler;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FreeformFinSet;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import org.xml.sax.SAXException;

import java.util.HashMap;
import java.util.Locale;

/**
 * A SAX handler for the RASAero Fin element. This is just an OpenRocket
 * TrapezoidFinSet.
 *
 * @author Sibo Van Gool <sibo.vangool@hotmail.com>
 */
public class FinHandler extends AbstractElementHandler {
    private final TrapezoidFinSet finSet = new TrapezoidFinSet();
    private final RocketComponent parent;

    /** Raw RASAero section name; null until read. */
    private String airfoilSection;
    /** FX1, FX3 and LERadius in metres; NaN until read. */
    private double fx1 = Double.NaN;
    private double fx3 = Double.NaN;
    private double leRadius = Double.NaN;

    public FinHandler(RocketComponent parent, WarningSet warnings) {
        if (parent == null) {
            throw new IllegalArgumentException("The parent component of a body tube may not be null.");
        }
        this.parent = parent;
        finSet.setName("Fin");
        ColorHandler.applyRASAeroColor(finSet, null); // Use default RASAero color
    }

    @Override
    public ElementHandler openElement(String element, HashMap<String, String> attributes, WarningSet warnings)
            throws SAXException {
        return PlainTextHandler.INSTANCE;
    }

    @Override
    public void closeElement(String element, HashMap<String, String> attributes, String content, WarningSet warnings)
            throws SAXException {
        try {
            // There is also a PartType element, but we don't need it

            if (RASAeroCommonConstants.FIN_COUNT.equals(element)) {
                finSet.setFinCount(Integer.parseInt(content));
            } else if (RASAeroCommonConstants.FIN_CHORD.equals(element)) {
                finSet.setRootChord(Double.parseDouble(content) / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH);
            } else if (RASAeroCommonConstants.FIN_SPAN.equals(element)) {
                finSet.setHeight(Double.parseDouble(content) / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH);
            } else if (RASAeroCommonConstants.FIN_SWEEP_DISTANCE.equals(element)) {
                finSet.setSweep(Double.parseDouble(content) / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH);
            } else if (RASAeroCommonConstants.FIN_TIP_CHORD.equals(element)) {
                finSet.setTipChord(Double.parseDouble(content) / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH);
            } else if (RASAeroCommonConstants.FIN_THICKNESS.equals(element)) {
                finSet.setThickness(Double.parseDouble(content) / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH);
            } else if (RASAeroCommonConstants.FIN_FX1.equals(element)) {
                // DATCOM x1: the leading-edge "diamond airfoil length", in inches. Which
                // sections use it is only known once AirfoilSection has been read, so the
                // edge geometry is resolved in endHandler().
                fx1 = Double.parseDouble(content) / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH;
            } else if (RASAeroCommonConstants.FIN_FX3.equals(element)) {
                // DATCOM x3: the trailing-edge "diamond airfoil length", in inches.
                fx3 = Double.parseDouble(content) / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH;
            } else if (RASAeroCommonConstants.FIN_LE_RADIUS.equals(element)) {
                leRadius = Double.parseDouble(content) / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH;
            } else if (RASAeroCommonConstants.AIRFOIL_SECTION.equals(element)) {
                airfoilSection = content;
                finSet.setCrossSection(
                        RASAeroCommonConstants.RASAERO_TO_OPENROCKET_FIN_CROSSSECTION(content, warnings));
            } else if (RASAeroCommonConstants.LOCATION.equals(element)) {
                // Location is the location of the front of the fin relative to the bottom of
                // the body tube
                finSet.setAxialMethod(AxialMethod.BOTTOM);
                double location = Double.parseDouble(content) / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH;
                location = -location + finSet.getLength();
                finSet.setAxialOffset(location);
            }
        } catch (NumberFormatException nfe) {
            warnings.add("Could not convert " + element + " value of " + content + ".  It is expected to be a number.");
        }
    }

    @Override
    public void endHandler(String element, HashMap<String, String> attributes, String content, WarningSet warnings)
            throws SAXException {
        super.endHandler(element, attributes, content, warnings);
        applyEdgeGeometry(warnings);
        if (parent instanceof BodyTube) {
            addFinToBodyTube();
        } else if (parent instanceof Transition) {
            addFinToTransition();
        } else {
            throw new IllegalArgumentException("Cannot add fin set to parent of type " + parent.getClass().getName());
        }
    }

    /**
     * Translate RASAero's section name, FX1, FX3 and LERadius into the FinSet edge geometry.
     * <p>
     * RASAero II Users Manual pp.14-17 (Figures 14a-c, 15): the "leading edge diamond airfoil
     * length" (FX1) and "trailing edge diamond airfoil length" (FX3) are measured parallel to
     * the body at half span. Hexagonal uses both; Double Wedge and Hexagonal Blunt-Base use
     * only FX1 (the double wedge's maximum-thickness line need not be at half chord); Single
     * Wedge, Biconvex, NACA, Rounded and Square use neither. LERadius applies to every section
     * except NACA, Rounded and Square. Inputs a section does not use are left over from
     * earlier edits in the RASAero GUI (e.g. the TwoToTango double wedges carry FX3 = 0.25),
     * and RASAero ignores them, so they are not imported.
     * <p>
     * OpenRocket stores all the flat-faced sections as HEXAGONAL:
     * <ul>
     *   <li>Hexagonal: x1 = FX1, x3 = FX3.</li>
     *   <li>Double Wedge: a hexagon with no flat, x1 = FX1, x3 = c_half - FX1.</li>
     *   <li>Hexagonal Blunt-Base: x1 = FX1, x3 = 0, trailing-edge thickness = t.</li>
     *   <li>Single Wedge: x1 = c_half (the wedge runs the whole chord), x3 = 0,
     *       trailing-edge thickness = t.</li>
     * </ul>
     * where c_half = (root + tip) / 2 is the chord at half span. Biconvex is AIRFOIL (whose
     * wave drag is the biconvex K = 16/3); a stated leading-edge radius (even zero) is what
     * tells it apart from "Subsonic NACA" on export.
     */
    private void applyEdgeGeometry(WarningSet warnings) {
        if (airfoilSection == null) {
            return;
        }
        double t = finSet.getThickness();
        double cHalf = 0.5 * (finSet.getRootChord() + finSet.getTipChord());
        boolean leRadiusApplies = true;
        switch (airfoilSection) {
            case RASAeroCommonConstants.CROSS_SECTION_HEXAGONAL:
                finSet.setLeadingEdgeBevelLength(fx1);
                finSet.setTrailingEdgeBevelLength(fx3);
                break;
            case RASAeroCommonConstants.CROSS_SECTION_DOUBLE_WEDGE: {
                double x1 = fx1;
                if (Double.isNaN(x1) || x1 <= 0 || x1 >= cHalf) {
                    warnings.add(String.format(Locale.ROOT, "Fin '%s': Double Wedge leading-edge length %.4g in is not"
                            + " inside the %.4g in half-span chord; assuming a symmetric double wedge.",
                            finSet.getName(), fx1 * RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH,
                            cHalf * RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH));
                    x1 = 0.5 * cHalf;
                }
                finSet.setLeadingEdgeBevelLength(x1);
                finSet.setTrailingEdgeBevelLength(cHalf - x1);
                break;
            }
            case RASAeroCommonConstants.CROSS_SECTION_HEXAGONAL_BLUNT_BASE:
                finSet.setLeadingEdgeBevelLength(fx1);
                finSet.setTrailingEdgeBevelLength(0);
                finSet.setTrailingEdgeThickness(t);
                break;
            case RASAeroCommonConstants.CROSS_SECTION_SINGLE_WEDGE:
                finSet.setLeadingEdgeBevelLength(cHalf);
                finSet.setTrailingEdgeBevelLength(0);
                finSet.setTrailingEdgeThickness(t);
                break;
            case RASAeroCommonConstants.CROSS_SECTION_BICONVEX:
                break;
            default:
                // Subsonic NACA, Rounded, Square (and unknown sections): no LE radius input.
                leRadiusApplies = false;
                break;
        }
        if (leRadiusApplies) {
            // A missing element on a section that takes it means a sharp edge, as in RASAero.
            finSet.setLeadingEdgeRadius(Double.isNaN(leRadius) ? 0 : leRadius);
        }
    }

    private void addFinToBodyTube() {
        parent.addChild(this.finSet);
    }

    private void addFinToTransition() {
        // You can only add freeform fins to a transition, that's why we need the
        // conversion
        FreeformFinSet fins = FreeformFinSet.convertFinSet(finSet);
        parent.addChild(fins);
    }
}
