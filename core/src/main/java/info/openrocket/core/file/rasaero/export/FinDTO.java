package info.openrocket.core.file.rasaero.export;

import info.openrocket.core.file.rasaero.CustomDoubleAdapter;
import info.openrocket.core.file.rasaero.RASAeroCommonConstants;
import info.openrocket.core.l10n.Translator;
import info.openrocket.core.logging.ErrorSet;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.util.MathUtil;
import info.openrocket.core.file.rasaero.export.RASAeroSaver.RASAeroExportException;
import info.openrocket.core.startup.Application;

import jakarta.xml.bind.annotation.XmlAccessType;
import jakarta.xml.bind.annotation.XmlAccessorType;
import jakarta.xml.bind.annotation.XmlElement;
import jakarta.xml.bind.annotation.XmlRootElement;
import jakarta.xml.bind.annotation.XmlTransient;
import jakarta.xml.bind.annotation.adapters.XmlJavaTypeAdapter;

@XmlRootElement(name = RASAeroCommonConstants.FIN)
@XmlAccessorType(XmlAccessType.FIELD)
public class FinDTO {
    @XmlElement(name = RASAeroCommonConstants.FIN_COUNT)
    private int count;
    @XmlElement(name = RASAeroCommonConstants.FIN_CHORD)
    @XmlJavaTypeAdapter(CustomDoubleAdapter.class)
    private Double chord;
    @XmlElement(name = RASAeroCommonConstants.FIN_SPAN)
    @XmlJavaTypeAdapter(CustomDoubleAdapter.class)
    private Double span;
    @XmlElement(name = RASAeroCommonConstants.FIN_SWEEP_DISTANCE)
    @XmlJavaTypeAdapter(CustomDoubleAdapter.class)
    private Double sweepDistance;
    @XmlElement(name = RASAeroCommonConstants.FIN_TIP_CHORD)
    @XmlJavaTypeAdapter(CustomDoubleAdapter.class)
    private Double tipChord;
    @XmlElement(name = RASAeroCommonConstants.FIN_THICKNESS)
    @XmlJavaTypeAdapter(CustomDoubleAdapter.class)
    private Double thickness;
    @XmlElement(name = RASAeroCommonConstants.FIN_LE_RADIUS)
    @XmlJavaTypeAdapter(CustomDoubleAdapter.class)
    private Double LERadius = 0.0d; // Leading edge radius
    @XmlElement(name = RASAeroCommonConstants.LOCATION)
    @XmlJavaTypeAdapter(CustomDoubleAdapter.class)
    private Double location;
    @XmlElement(name = RASAeroCommonConstants.AIRFOIL_SECTION)
    private String airfoilSection;
    @XmlElement(name = RASAeroCommonConstants.FIN_FX1)
    @XmlJavaTypeAdapter(CustomDoubleAdapter.class)
    private Double FX1 = 0.0d;
    @XmlElement(name = RASAeroCommonConstants.FIN_FX3)
    @XmlJavaTypeAdapter(CustomDoubleAdapter.class)
    private Double FX3 = 0.0d;

    @XmlTransient
    private static final Translator trans = Application.getTranslator();

    /**
     * We need a default no-args constructor.
     */
    public FinDTO() {
    }

    public FinDTO(TrapezoidFinSet fin, WarningSet warnings, ErrorSet errors) throws RASAeroExportException {
        int finCount = fin.getFinCount();
        if (finCount < 3 || finCount > 8) {
            throw new RASAeroExportException(
                    String.format(trans.get("RASAeroExport.error20"), fin.getName()));
        }

        setCount(fin.getFinCount());
        setChord(fin.getRootChord() * RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH);
        setTipChord(fin.getTipChord() * RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH);
        setSpan(fin.getSpan() * RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH);
        setSweepDistance(fin.getSweep() * RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH);
        setThickness(fin.getThickness() * RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH);
        String section = rasaeroSection(fin, warnings);
        setAirfoilSection(section);
        setLocation((-fin.getAxialOffset(AxialMethod.BOTTOM) + fin.getLength())
                * RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH);

        // Carry the edge geometry back out where it is known, so a RASAero -> OpenRocket ->
        // RASAero round trip preserves what the drag model depends on. Unknown stays 0.0,
        // which is what RASAero itself writes for "unspecified". The inverse of
        // FinHandler.applyEdgeGeometry: FX1 for the sections with a leading-edge wedge, FX3
        // for Hexagonal and Double Wedge (RASAero ignores it for the double wedge, whose
        // trailing wedge is the rest of the chord, but writing it keeps the geometry visible),
        // and LERadius for the sections that accept one.
        double inch = RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH;
        double x1 = fin.getLeadingEdgeBevelLength();
        double x3 = fin.getTrailingEdgeBevelLength();
        boolean usesFX1 = RASAeroCommonConstants.CROSS_SECTION_HEXAGONAL.equals(section)
                || RASAeroCommonConstants.CROSS_SECTION_DOUBLE_WEDGE.equals(section)
                || RASAeroCommonConstants.CROSS_SECTION_HEXAGONAL_BLUNT_BASE.equals(section);
        boolean usesFX3 = RASAeroCommonConstants.CROSS_SECTION_HEXAGONAL.equals(section)
                || RASAeroCommonConstants.CROSS_SECTION_DOUBLE_WEDGE.equals(section);
        if (usesFX1 && !Double.isNaN(x1)) {
            setFX1(x1 * inch);
        }
        if (usesFX3 && !Double.isNaN(x3)) {
            setFX3(x3 * inch);
        }
        double leRadius = fin.getLeadingEdgeRadius();
        if (!Double.isNaN(leRadius) && !RASAeroCommonConstants.CROSS_SECTION_SUBSONIC_NACA.equals(section)
                && !RASAeroCommonConstants.CROSS_SECTION_ROUNDED.equals(section)
                && !RASAeroCommonConstants.CROSS_SECTION_SQUARE.equals(section)) {
            setLERadius(leRadius * inch);
        }
    }

    /** Relative tolerance for recognising a double wedge or a full-chord single wedge. */
    private static final double SECTION_TOLERANCE = 1e-3;

    /**
     * The RASAero section name for an OpenRocket fin, recovering the RASAero sections that the
     * importer stores as HEXAGONAL or AIRFOIL plus edge geometry:
     * <ul>
     *   <li>HEXAGONAL with a blunt trailing edge (trailing-edge thickness = t): Single Wedge
     *       when the leading wedge spans the half-span chord, else Hexagonal Blunt-Base;</li>
     *   <li>HEXAGONAL with leading + trailing wedge = half-span chord (no flat): Double Wedge;</li>
     *   <li>other HEXAGONAL: Hexagonal;</li>
     *   <li>AIRFOIL with a stated leading-edge radius: Biconvex (RASAero takes no LE radius
     *       for NACA); other AIRFOIL: Subsonic NACA.</li>
     * </ul>
     */
    static String rasaeroSection(TrapezoidFinSet fin, WarningSet warnings) {
        FinSet.CrossSection crossSection = fin.getCrossSection();
        if (crossSection == FinSet.CrossSection.HEXAGONAL) {
            double t = fin.getThickness();
            double cHalf = 0.5 * (fin.getRootChord() + fin.getTipChord());
            double x1 = fin.getLeadingEdgeBevelLength();
            double x3 = fin.getTrailingEdgeBevelLength();
            double tTE = fin.getTrailingEdgeThickness();
            double tol = SECTION_TOLERANCE * Math.max(cHalf, MathUtil.EPSILON);
            if (!Double.isNaN(tTE) && t > 0 && tTE >= (1 - SECTION_TOLERANCE) * t) {
                if (!Double.isNaN(x1) && x1 >= cHalf - tol) {
                    return RASAeroCommonConstants.CROSS_SECTION_SINGLE_WEDGE;
                }
                return RASAeroCommonConstants.CROSS_SECTION_HEXAGONAL_BLUNT_BASE;
            }
            if (!Double.isNaN(x1) && !Double.isNaN(x3) && x1 > 0 && x3 > 0
                    && Math.abs(x1 + x3 - cHalf) <= tol) {
                return RASAeroCommonConstants.CROSS_SECTION_DOUBLE_WEDGE;
            }
            return RASAeroCommonConstants.CROSS_SECTION_HEXAGONAL;
        }
        if (crossSection == FinSet.CrossSection.AIRFOIL && !Double.isNaN(fin.getLeadingEdgeRadius())) {
            return RASAeroCommonConstants.CROSS_SECTION_BICONVEX;
        }
        return RASAeroCommonConstants.OPENROCKET_TO_RASAERO_FIN_CROSSSECTION(crossSection, warnings);
    }

    public int getCount() {
        return count;
    }

    public void setCount(int count) {
        this.count = count;
    }

    public Double getChord() {
        return chord;
    }

    public void setChord(Double chord) {
        this.chord = chord;
    }

    public Double getSpan() {
        return span;
    }

    public void setSpan(Double span) {
        this.span = span;
    }

    public Double getSweepDistance() {
        return sweepDistance;
    }

    public void setSweepDistance(Double sweepDistance) {
        this.sweepDistance = sweepDistance;
    }

    public Double getTipChord() {
        return tipChord;
    }

    public void setTipChord(Double tipChord) {
        this.tipChord = tipChord;
    }

    public Double getThickness() {
        return thickness;
    }

    public void setThickness(Double thickness) {
        this.thickness = thickness;
    }

    public Double getLERadius() {
        return LERadius;
    }

    public void setLERadius(Double LERadius) {
        this.LERadius = LERadius;
    }

    public Double getLocation() {
        return location;
    }

    public void setLocation(Double location) {
        this.location = location;
    }

    public String getAirfoilSection() {
        return airfoilSection;
    }

    public void setAirfoilSection(String airfoilSection) {
        this.airfoilSection = airfoilSection;
    }

    public Double getFX1() {
        return FX1;
    }

    public void setFX1(Double FX1) {
        this.FX1 = FX1;
    }

    public Double getFX3() {
        return FX3;
    }

    public void setFX3(Double FX3) {
        this.FX3 = FX3;
    }
}
