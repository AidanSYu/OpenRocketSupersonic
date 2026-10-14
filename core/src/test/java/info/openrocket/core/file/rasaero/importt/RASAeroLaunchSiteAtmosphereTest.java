package info.openrocket.core.file.rasaero.importt;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.io.File;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AblationConfig;
import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.models.atmosphere.ExtendedISAModel;
import info.openrocket.core.simulation.SimulationOptions;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestRepo;

/**
 * The RASAero launch-site atmosphere switch ({@link AblationConfig#rasaeroLaunchSiteAtmosphere}):
 * RASAero II Users Manual, "Launch Site Inputs": a standard-day pressure at the site elevation,
 * the entered temperature, and an entered barometric pressure read as sea-level reduced.
 */
public class RASAeroLaunchSiteAtmosphereTest extends BaseTestCase {

	private static final ExtendedISAModel ISA = new ExtendedISAModel();

	@AfterEach
	void reset() {
		AblationConfig.reset();
	}

	private static SimulationOptions load(String name) throws Exception {
		File f = TestRepo.find("simvreal/RasAero Sims/" + name);
		assumeTrue(f != null, "SimVReal corpus not found");
		OpenRocketDocument doc = new GeneralRocketLoader(f).load();
		return doc.getSimulations().get(0).getOptions();
	}

	@Test
	void elevationOnlyGivesStandardDayStationPressure() throws Exception {
		AblationConfig.setRasaeroLaunchSiteAtmosphere(true);
		SimulationOptions o = load("Raven.CDX1"); // 2750 ft, 100 F, pressure 0
		assertFalse(o.isISAAtmosphere());
		assertEquals(2750 * 0.3048, o.getLaunchAltitude(), 0.01);
		assertEquals((100 + 459.67) * 5.0 / 9.0, o.getLaunchTemperature(), 1e-6);
		assertEquals(ISA.getConditions(o.getLaunchAltitude()).getPressure(), o.getLaunchPressure(), 1.0);
		assertEquals(91_740, o.getLaunchPressure(), 150); // standard day at 838 m
	}

	@Test
	void barometricPressureIsSeaLevelReduced() throws Exception {
		AblationConfig.setRasaeroLaunchSiteAtmosphere(true);
		SimulationOptions o = load("Blister.CDX1"); // 2400 ft, 30.05 inHg
		double seaLevel = 30.05 / 0.000295301;
		double expected = seaLevel * ISA.getConditions(o.getLaunchAltitude()).getPressure()
				/ ExtendedISAModel.STANDARD_PRESSURE;
		assertEquals(expected, o.getLaunchPressure(), 1.0);
	}

	@Test
	void switchOffKeepsPreferenceAtmosphere() throws Exception {
		AblationConfig.setRasaeroLaunchSiteAtmosphere(false);
		SimulationOptions o = load("Raven.CDX1");
		// The test preferences: ISA flag false and sea-level pressure, whatever the elevation.
		assertEquals(ExtendedISAModel.STANDARD_PRESSURE, o.getLaunchPressure(), 1e-9);
	}
}
