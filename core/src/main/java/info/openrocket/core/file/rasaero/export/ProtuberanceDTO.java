package info.openrocket.core.file.rasaero.export;

import info.openrocket.core.file.rasaero.CustomDoubleAdapter;
import info.openrocket.core.file.rasaero.RASAeroCommonConstants;

import jakarta.xml.bind.annotation.XmlAccessType;
import jakarta.xml.bind.annotation.XmlAccessorType;
import jakarta.xml.bind.annotation.XmlElement;
import jakarta.xml.bind.annotation.XmlRootElement;
import jakarta.xml.bind.annotation.XmlType;
import jakarta.xml.bind.annotation.adapters.XmlJavaTypeAdapter;

/**
 * The RASAero {@code <Protuberance>} block of a body tube or booster: total frontal areas
 * (square inches) per protuberance type, and two inclined-plate angle groups (degrees).
 * Built from the rail buttons the importer creates for protuberances (see
 * {@link info.openrocket.core.file.rasaero.importt.ProtuberanceHandler}).
 */
@XmlRootElement(name = RASAeroCommonConstants.PROTUBERANCE)
@XmlAccessorType(XmlAccessType.FIELD)
@XmlType(propOrder = {
        "streamlinedNoBaseDrag",
        "streamlinedWithBaseDrag",
        "inclinedPlate1Angle",
        "inclinedPlate1FrontalArea",
        "inclinedPlate2Angle",
        "inclinedPlate2FrontalArea"
})
public class ProtuberanceDTO {
    @XmlElement(name = RASAeroCommonConstants.PROTUBERANCE_STREAMLINED_NO_BASE_DRAG)
    @XmlJavaTypeAdapter(CustomDoubleAdapter.class)
    private Double streamlinedNoBaseDrag = 0.0d;
    @XmlElement(name = RASAeroCommonConstants.PROTUBERANCE_STREAMLINED_WITH_BASE_DRAG)
    @XmlJavaTypeAdapter(CustomDoubleAdapter.class)
    private Double streamlinedWithBaseDrag = 0.0d;
    @XmlElement(name = RASAeroCommonConstants.PROTUBERANCE_INCLINED_PLATE1_ANGLE)
    @XmlJavaTypeAdapter(CustomDoubleAdapter.class)
    private Double inclinedPlate1Angle = 0.0d;
    @XmlElement(name = RASAeroCommonConstants.PROTUBERANCE_INCLINED_PLATE1_AREA)
    @XmlJavaTypeAdapter(CustomDoubleAdapter.class)
    private Double inclinedPlate1FrontalArea = 0.0d;
    @XmlElement(name = RASAeroCommonConstants.PROTUBERANCE_INCLINED_PLATE2_ANGLE)
    @XmlJavaTypeAdapter(CustomDoubleAdapter.class)
    private Double inclinedPlate2Angle = 0.0d;
    @XmlElement(name = RASAeroCommonConstants.PROTUBERANCE_INCLINED_PLATE2_AREA)
    @XmlJavaTypeAdapter(CustomDoubleAdapter.class)
    private Double inclinedPlate2FrontalArea = 0.0d;

    /**
     * We need a default no-args constructor.
     */
    public ProtuberanceDTO() {
    }

    /** Add frontal area to the streamlined, no-base-drag total. */
    public void addStreamlinedNoBaseDrag(double areaInch2) {
        streamlinedNoBaseDrag += areaInch2;
    }

    /** Add frontal area to the streamlined, with-base-drag total. */
    public void addStreamlinedWithBaseDrag(double areaInch2) {
        streamlinedWithBaseDrag += areaInch2;
    }

    /**
     * Add an inclined-plate frontal area. Plates with the same angle are totalled, as RASAero
     * requires; a third distinct angle does not fit the file format.
     *
     * @return false if both plate groups already hold other angles
     */
    public boolean addInclinedPlate(double angleDeg, double areaInch2) {
        if (inclinedPlate1FrontalArea == 0 || inclinedPlate1Angle == angleDeg) {
            inclinedPlate1Angle = angleDeg;
            inclinedPlate1FrontalArea += areaInch2;
            return true;
        }
        if (inclinedPlate2FrontalArea == 0 || inclinedPlate2Angle == angleDeg) {
            inclinedPlate2Angle = angleDeg;
            inclinedPlate2FrontalArea += areaInch2;
            return true;
        }
        return false;
    }

    public Double getStreamlinedNoBaseDrag() {
        return streamlinedNoBaseDrag;
    }

    public Double getStreamlinedWithBaseDrag() {
        return streamlinedWithBaseDrag;
    }

    public Double getInclinedPlate1Angle() {
        return inclinedPlate1Angle;
    }

    public Double getInclinedPlate1FrontalArea() {
        return inclinedPlate1FrontalArea;
    }

    public Double getInclinedPlate2Angle() {
        return inclinedPlate2Angle;
    }

    public Double getInclinedPlate2FrontalArea() {
        return inclinedPlate2FrontalArea;
    }
}
