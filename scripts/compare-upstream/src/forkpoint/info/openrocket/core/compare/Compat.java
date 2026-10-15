package info.openrocket.core.compare;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import com.google.inject.AbstractModule;
import com.google.inject.Guice;
import com.google.inject.Module;
import com.google.inject.util.Modules;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.database.motor.MotorDatabase;
import info.openrocket.core.database.motor.ThrustCurveMotorSet;
import info.openrocket.core.database.motor.ThrustCurveMotorSetDatabase;
import info.openrocket.core.file.rasaero.RASAeroMotorsLoader;
import info.openrocket.core.l10n.DebugTranslator;
import info.openrocket.core.l10n.Translator;
import info.openrocket.core.models.atmosphere.AtmosphericModel;
import info.openrocket.core.models.atmosphere.ExtendedISAModel;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.preferences.ApplicationPreferences;
import info.openrocket.core.simulation.SimulationOptions;
import info.openrocket.core.startup.Application;

/**
 * The stock-OpenRocket side of the comparison harness for upstream OpenRocket at the fork point of
 * OpenRocket Plus (1a6bdda98), whose atmosphere model has a humidity argument; otherwise the same as
 * the 24.12 variant.
 */
public final class Compat {

	/** Output label; -PcompareVariant overrides it (e.g. for an upstream build other than 24.12). */
	public static final String VARIANT = CompareEnv.setting("variant", "openrocket-forkpoint-1a6bdda98");

	private Compat() {
	}

	/**
	 * Installs the application services the way stock OpenRocket's own unit tests do
	 * ({@code BaseTestCase}: {@code ServicesForTesting} with a debug translator, plus the plugin
	 * module), optionally with the preferences of a fresh installation instead of the test
	 * preferences.
	 *
	 * <p>Motors: stock OpenRocket's RASAero importer looks motors up only in the application motor
	 * database ({@code RASAeroMotorsLoader} copies {@code getMotorSets()} once), and its .ork
	 * loader finds motors only in that database. The given motors are therefore bound as the
	 * motor database, each in its own set and in the given order, so the importer's "first
	 * designation match" picks the same thrust curve as OpenRocket Plus's motor cache (searched in
	 * load order).
	 */
	public static void installInjector(boolean defaultPreferences, List<ThrustCurveMotor> motors) {
		OrderedDatabase db = new OrderedDatabase(motors);
		List<Module> overrides = new ArrayList<>();
		overrides.add(new AbstractModule() {
			@Override
			protected void configure() {
				bind(Translator.class).toInstance(new DebugTranslator(null));
				bind(ThrustCurveMotorSetDatabase.class).toInstance(db);
				bind(MotorDatabase.class).toInstance(db);
				if (defaultPreferences) {
					bind(ApplicationPreferences.class).toInstance(new DefaultPreferences());
				}
			}
		});
		Application.setInjector(Guice.createInjector(Modules.override(new ServicesForTesting()).with(overrides),
				new PluginModule()));
		// The importer caches the database's motors on first use; start from the database above.
		RASAeroMotorsLoader.clearAllMotors();
	}

	/** The atmosphere the simulation flies for these options (mirrors SimulationOptions' private getter). */
	public static AtmosphericModel atmosphere(SimulationOptions o) {
		if (o.isISAAtmosphere()) {
			return new ExtendedISAModel();
		}
		return new ExtendedISAModel(o.getLaunchAltitude(), o.getLaunchTemperature(), o.getLaunchPressure(),
				o.getLaunchRelativeHumidity());
	}

	/** A motor database whose motor sets are returned one motor each, in load order. */
	static final class OrderedDatabase extends ThrustCurveMotorSetDatabase {
		private final List<ThrustCurveMotorSet> ordered = new ArrayList<>();

		OrderedDatabase(List<ThrustCurveMotor> motors) {
			for (ThrustCurveMotor m : motors) {
				addMotor(m); // grouped sets, used by findMotors() (the .ork motor lookup)
				ThrustCurveMotorSet single = new ThrustCurveMotorSet();
				single.addMotor(m);
				ordered.add(single);
			}
		}

		@Override
		public List<ThrustCurveMotorSet> getMotorSets() {
			return Collections.unmodifiableList(ordered);
		}
	}

	/** Sets the nozzle exit diameter used for the pressure-thrust correction; false when the program has none. */
	public static boolean setNozzleExitDiameterForStage(SimulationOptions o, int stage, double diameterM) {
		return false; // stock OpenRocket has no nozzle-exit (pressure thrust) input
	}
}
