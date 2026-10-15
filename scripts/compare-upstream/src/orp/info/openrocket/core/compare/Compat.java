package info.openrocket.core.compare;

import java.util.ArrayList;
import java.util.List;

import com.google.inject.AbstractModule;
import com.google.inject.Guice;
import com.google.inject.Module;
import com.google.inject.util.Modules;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.database.motor.MotorDatabase;
import info.openrocket.core.database.motor.ThrustCurveMotorSetDatabase;
import info.openrocket.core.file.rasaero.RASAeroMotorsLoader;
import info.openrocket.core.models.atmosphere.AtmosphericModel;
import info.openrocket.core.models.atmosphere.ExtendedISAModel;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.preferences.ApplicationPreferences;
import info.openrocket.core.simulation.SimulationOptions;
import info.openrocket.core.startup.Application;

/** The OpenRocket Plus side of the comparison harness. */
public final class Compat {

	public static final String VARIANT = "openrocket-plus";

	private Compat() {
	}

	/**
	 * Installs the application services the way OpenRocket Plus's benchmark tests do
	 * ({@code BaseTestCase}: {@code ServicesForTesting} overridden by the plugin module),
	 * optionally with the preferences of a fresh installation. Motors go into the RASAero motor
	 * cache in load order, exactly as SimVRealBenchmarkTest and RASAeroPublishedComparisonTest
	 * load them; the motor database is empty (.ork files of OpenRocket Plus carry their thrust
	 * curves inline, as SoundingRocketCorpusV2Test relies on).
	 */
	public static void installInjector(boolean defaultPreferences, List<ThrustCurveMotor> motors) {
		List<Module> overrides = new ArrayList<>();
		overrides.add(new PluginModule());
		overrides.add(new AbstractModule() {
			@Override
			protected void configure() {
				bind(MotorDatabase.class).toInstance(new ThrustCurveMotorSetDatabase());
				if (defaultPreferences) {
					bind(ApplicationPreferences.class).toInstance(new DefaultPreferences());
				}
			}
		});
		Application.setInjector(Guice.createInjector(Modules.override(new ServicesForTesting()).with(overrides)));
		RASAeroMotorsLoader.clearAllMotors();
		for (ThrustCurveMotor m : motors) {
			RASAeroMotorsLoader.addMotorToCache(m);
		}
	}

	/** The atmosphere the simulation flies for these options (mirrors SimulationOptions' private getter). */
	public static AtmosphericModel atmosphere(SimulationOptions o) {
		if (o.isISAAtmosphere()) {
			return new ExtendedISAModel();
		}
		return new ExtendedISAModel(o.getLaunchAltitude(), o.getLaunchTemperature(), o.getLaunchPressure(),
				o.getLaunchRelativeHumidity());
	}

	/** Sets the nozzle exit diameter used for the pressure-thrust correction; false when the program has none. */
	public static boolean setNozzleExitDiameterForStage(SimulationOptions o, int stage, double diameterM) {
		o.setNozzleExitDiameterForStage(stage, diameterM);
		return true;
	}
}
