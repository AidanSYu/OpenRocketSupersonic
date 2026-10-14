package info.openrocket.core.file.rasaero.importt;

import info.openrocket.core.aerodynamics.AblationConfig;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.file.rasaero.RASAeroCommonConstants;
import info.openrocket.core.file.simplesax.AbstractElementHandler;
import info.openrocket.core.file.simplesax.ElementHandler;
import info.openrocket.core.file.simplesax.PlainTextHandler;
import info.openrocket.core.models.atmosphere.ExtendedISAModel;
import info.openrocket.core.simulation.SimulationOptions;
import org.xml.sax.SAXException;

import java.util.HashMap;

/**
 * Reads the RASAero launch site information, creates a new (empty) simulation
 * in the OpenRocket document and
 * applies the RASAero launch site information to the simulation.
 *
 * @author Sibo Van Gool <sibo.vangool@hotmail.com>
 */
public class LaunchSiteHandler extends AbstractElementHandler {
    private final SimulationOptions launchSiteSettings;
    /** The file's launch-site pressure in Pa (RASAero: sea-level reduced barometric pressure), 0 if not given. */
    private double filePressure = 0;
    /** The file's launch-site temperature in K, NaN if not given. */
    private double fileTemperature = Double.NaN;

    public LaunchSiteHandler(final SimulationOptions launchSiteSettings) {
        this.launchSiteSettings = launchSiteSettings;
    }

    @Override
    public ElementHandler openElement(String element, HashMap<String, String> attributes, WarningSet warnings)
            throws SAXException {
        if (RASAeroCommonConstants.LAUNCH_ALTITUDE.equals(element)
                || RASAeroCommonConstants.LAUNCH_PRESSURE.equals(element)
                || RASAeroCommonConstants.LAUNCH_ROD_ANGLE.equals(element)
                || RASAeroCommonConstants.LAUNCH_ROD_LENGTH.equals(element)
                || RASAeroCommonConstants.LAUNCH_TEMPERATURE.equals(element)
                || RASAeroCommonConstants.LAUNCH_WIND_SPEED.equals(element)) {
            return PlainTextHandler.INSTANCE;
        }
        warnings.add("Unknown element " + element + " for launch site, ignoring.");
        return null;
    }

    @Override
    public void closeElement(String element, HashMap<String, String> attributes, String content, WarningSet warnings)
            throws SAXException {
        try {
            if (RASAeroCommonConstants.LAUNCH_ALTITUDE.equals(element)) {
                launchSiteSettings.setLaunchAltitude(
                        Double.parseDouble(content) / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_ALTITUDE);
            } else if (RASAeroCommonConstants.LAUNCH_PRESSURE.equals(element)) {
                double pressureInHg = Double.parseDouble(content);
                filePressure = Math.max(0, pressureInHg / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_PRESSURE);
                // RASAero uses 0 to mean "use standard atmosphere pressure"
                if (pressureInHg > 0) {
                    launchSiteSettings.setLaunchPressure(
                            pressureInHg / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_PRESSURE);
                }
                // else: leave at default ISA pressure
            } else if (RASAeroCommonConstants.LAUNCH_ROD_ANGLE.equals(element)) {
                launchSiteSettings.setLaunchRodAngle(
                        Double.parseDouble(content) / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_ANGLE);
            } else if (RASAeroCommonConstants.LAUNCH_ROD_LENGTH.equals(element)) {
                launchSiteSettings.setLaunchRodLength(
                        Double.parseDouble(content) / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_ALTITUDE);
            } else if (RASAeroCommonConstants.LAUNCH_TEMPERATURE.equals(element)) {
                fileTemperature = RASAeroCommonConstants.RASAERO_TO_OPENROCKET_TEMPERATURE(Double.parseDouble(content));
                launchSiteSettings.setLaunchTemperature(fileTemperature);
            } else if (RASAeroCommonConstants.LAUNCH_WIND_SPEED.equals(element)) {
                launchSiteSettings.getAverageWindModel().setAverage(
                        Double.parseDouble(content) / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_SPEED);
            }
        } catch (NumberFormatException e) {
            warnings.add("Invalid number format for element " + element + ", ignoring.");
        }
    }

    /**
     * With {@link AblationConfig#rasaeroLaunchSiteAtmosphere} on, sets the atmosphere the way
     * RASAero II defines its launch-site inputs (RASAero II Users Manual, "Launch Site Inputs"):
     * the launch-site elevation anchors a standard-day pressure, the temperature anchors the
     * temperature, and an entered barometric pressure is "the pressure that would be present at
     * sea level", so the station pressure is that value times the standard-day ratio
     * p_ISA(h) / p_0. Off, the ISA flag and the pressure come from the preferences (see the switch).
     */
    @Override
    public void endHandler(String element, HashMap<String, String> attributes, String content, WarningSet warnings)
            throws SAXException {
        if (!AblationConfig.rasaeroLaunchSiteAtmosphere) {
            return;
        }
        double altitude = launchSiteSettings.getLaunchAltitude();
        double standardStation = STANDARD_ATMOSPHERE.getConditions(altitude).getPressure();
        double station = filePressure > 0
                ? filePressure * standardStation / ExtendedISAModel.STANDARD_PRESSURE
                : standardStation;
        double temperature = Double.isNaN(fileTemperature)
                ? STANDARD_ATMOSPHERE.getConditions(altitude).getTemperature()
                : fileTemperature;
        launchSiteSettings.setISAAtmosphere(false);
        launchSiteSettings.setLaunchTemperature(temperature);
        launchSiteSettings.setLaunchPressure(station);
    }

    private static final ExtendedISAModel STANDARD_ATMOSPHERE = new ExtendedISAModel();
}
