package info.openrocket.core.aerodynamics;

/**
 * Model-sensitivity knobs used by the model-ablation and parameter-sensitivity
 * test harnesses. Each knob either switches one model mechanism back to a simpler
 * baseline (e.g. subsonic passthrough for ShockGeometry, the original Barrowman
 * fin-body interference instead of Pitts-Nielsen-Kaattari, incompressible skin
 * friction instead of Van Driest II) or perturbs one model parameter.
 * <p>
 * Every default is the exact production value -- a scale of 1.0, a flag of
 * {@code false}, or the nominal parameter -- so the calculators behave exactly as
 * production while the knobs are untouched. They are set only programmatically
 * (directly or through the setters, then {@link #reset()}); nothing reads them from
 * system properties or the UI. Whenever any knob is away from its default,
 * {@link BarrowmanCalculator} adds {@link info.openrocket.core.logging.Warning#ABLATION_ACTIVE}
 * to the warnings of every evaluation, so a non-default knob can never silently
 * alter user results.
 *
 * <p><b>Thread-safety:</b> the knobs are global. The test harnesses write them from
 * the test thread before a simulation starts and reset them after it has finished;
 * the fields are {@code volatile} for visibility across the simulation thread.
 */
public final class AblationConfig {

	/** Nominal Van Driest II recovery factor (NASA TN D-6945). */
	public static final double DEFAULT_VD2_RECOVERY = 0.88;
	/** Nominal Devan-Ashwood base drag intercept A. */
	public static final double DEFAULT_BASE_DRAG_A = 0.064;
	/** Nominal slender-body decay end Mach. */
	public static final double DEFAULT_SLENDER_BODY_DECAY_END = 5.0;

	/** Disable {@link ShockGeometry#compute} pre-pass (force subsonic singleton). */
	public static volatile boolean disableShockGeometry = false;

	/** Disable Van Driest II compressible skin-friction transformation (use incompressible Cf). */
	public static volatile boolean disableVanDriestII = false;

	/**
	 * Disable the subsonic-leading-edge lift reduction on K1 in {@code FinSetCalc.k1Effective}
	 * (the fin then uses the Busemann/Ackeret 2/beta). Historical name: it once disabled a K1 floor.
	 */
	public static volatile boolean disableK1Floor = false;

	/** Disable corpus-anchored finned-body base augmentation. */
	public static volatile boolean disableFinnedBaseCore = false;

	/** Disable DATCOM 4.1.5.1 supersonic fin wave drag (returns 0). */
	public static volatile boolean disableDatcomFinWaveDrag = false;

	// ---- Drag build-up model choices (drag lane, 2026-10) --------------------------------
	// Each is a physically motivated alternative whose production default is chosen by the
	// DEFAULT_* constant beside it; anyActive() compares against that constant, so flipping a
	// default is a one-line change and a knob away from it still raises ABLATION_ACTIVE.

	/**
	 * Production default of {@link #forebodyViscousBaseDrag}: body base drag below M 1.5 set by the
	 * viscous forebody drag (Hoerner 1965 Eq. 3-34, fins included), anchored to Hart's sting-free
	 * free flights (NACA RM L52E06), instead of the 0.12 + 0.13 M^2 curve times the finned-body
	 * augmentation. OFF by default: it reproduces Hart's finless and finned bases to 3% and 9%
	 * (the old model over-predicts the finned base by 60-110%), but it raises SimVReal MAE from
	 * 5.6% to 11.6%, so the corpus flights carry drag the external data do not support. The owner
	 * decides; see BaseDragForebodyViscousTest.
	 */
	public static final boolean DEFAULT_FOREBODY_VISCOUS_BASE_DRAG = false;
	/** See {@link #DEFAULT_FOREBODY_VISCOUS_BASE_DRAG}. */
	public static volatile boolean forebodyViscousBaseDrag = DEFAULT_FOREBODY_VISCOUS_BASE_DRAG;

	/**
	 * Production default of {@link #finFrictionAtMacReynolds}: fin skin friction at the fin's own
	 * (MAC) Reynolds number and roughness cut-off, as in a component build-up (Raymer Sec. 12.5.3,
	 * DATCOM 4.1.5.1). ON: the earlier OFF default evaluated fin friction at the body Reynolds
	 * number, which the corpus only tolerated because the test atmosphere was 8-14% too dense
	 * (see {@link #DEFAULT_RASAERO_LAUNCH_SITE_ATMOSPHERE}).
	 */
	public static final boolean DEFAULT_FIN_FRICTION_AT_MAC_REYNOLDS = true;
	/** See {@link #DEFAULT_FIN_FRICTION_AT_MAC_REYNOLDS}. */
	public static volatile boolean finFrictionAtMacReynolds = DEFAULT_FIN_FRICTION_AT_MAC_REYNOLDS;

	/**
	 * Production default of {@link #slenderBodyPressureDrag}: the "Fix C" slender-body supersonic
	 * pressure drag. OFF: it was sized to corpus residuals, and the source it cited (Hoerner 1965
	 * Ch. XVII-XVIII) treats the drag of a cylindrical body portion as skin friction only.
	 */
	public static final boolean DEFAULT_SLENDER_BODY_PRESSURE_DRAG = false;
	/** See {@link #DEFAULT_SLENDER_BODY_PRESSURE_DRAG}. */
	public static volatile boolean slenderBodyPressureDrag = DEFAULT_SLENDER_BODY_PRESSURE_DRAG;

	/** Production default of {@link #railButtonBoundaryLayerImmersion}: rail-button face drag integrated over the 1/7-power boundary layer at every Mach (Hoerner 1965 p. 5-6 Eq. 9). */
	public static final boolean DEFAULT_RAIL_BUTTON_BL_IMMERSION = true;
	/** See {@link #DEFAULT_RAIL_BUTTON_BL_IMMERSION}. */
	public static volatile boolean railButtonBoundaryLayerImmersion = DEFAULT_RAIL_BUTTON_BL_IMMERSION;

	/**
	 * Production default of {@link #rasaeroLaunchSiteAtmosphere}: a RASAero .CDX1 import sets the
	 * simulation atmosphere the way RASAero II defines its launch-site inputs (RASAero II Users
	 * Manual, "Launch Site Inputs"): the file's temperature at the site, the station pressure of a
	 * standard day at the site elevation, and a non-zero file pressure read as the sea-level
	 * reduced barometric pressure (station pressure = file pressure x p_ISA(h) / p_0). ON. Off, the
	 * importer leaves the ISA flag and pressure to the application preferences: the app then flies
	 * pure ISA (the file temperature is ignored), and the test preferences fly the file temperature
	 * at sea-level pressure (101325 Pa) at the site elevation, 8-14% too dense at the 700-1200 m
	 * corpus sites. The SimVReal headline numbers measured under that dense atmosphere (MAE [earlier figure])
	 * were an artefact of it; see SimVRealBenchmarkTest.
	 */
	public static final boolean DEFAULT_RASAERO_LAUNCH_SITE_ATMOSPHERE = true;
	/** See {@link #DEFAULT_RASAERO_LAUNCH_SITE_ATMOSPHERE}. Read when a .CDX1 file is loaded. */
	public static volatile boolean rasaeroLaunchSiteAtmosphere = DEFAULT_RASAERO_LAUNCH_SITE_ATMOSPHERE;

	/**
	 * Supersonic skin friction on the transient skin temperature rather than on an adiabatic wall.
	 * The simulation integrates the airframe skin temperature under aerodynamic heating
	 * ({@link info.openrocket.core.simulation.SkinTemperatureModel}) and the Van Driest II friction
	 * and the rough-wall density ratio use it (Sommer &amp; Short, NACA TN 3391; Loposer &amp; Rumsey,
	 * NACA RM L54G14). Off reproduces the adiabatic-wall friction. Aerodynamic queries outside a
	 * simulation are adiabatic either way.
	 */
	public static final boolean DEFAULT_SKIN_TEMPERATURE_FRICTION = true;
	/** See {@link #DEFAULT_SKIN_TEMPERATURE_FRICTION}. */
	public static volatile boolean skinTemperatureFriction = DEFAULT_SKIN_TEMPERATURE_FRICTION;

	/** Multiplicative scale applied to the total {@code totalForces.setCD(...)} result. */
	public static volatile double cdScale = 1.0;
	/** Van Driest II recovery factor. */
	public static volatile double vd2RecoveryOverride = DEFAULT_VD2_RECOVERY;
	/** Multiplicative scale applied to Modified Newtonian Cp_max in SymmetricComponentCalc. */
	public static volatile double cpMaxScale = 1.0;
	/** Devan-Ashwood base drag intercept A. */
	public static volatile double baseDragAOverride = DEFAULT_BASE_DRAG_A;
	/** Slender-body decay end Mach. */
	public static volatile double slenderBodyDecayEndOverride = DEFAULT_SLENDER_BODY_DECAY_END;
	/** Multiplicative scale applied to atmospheric density. */
	public static volatile double atmosphericDensityScale = 1.0;

	private AblationConfig() {
		// utility
	}

	/** Reset all knobs to their production defaults. */
	public static synchronized void reset() {
		disableShockGeometry = false;
		disableVanDriestII = false;
		disableK1Floor = false;
		disableFinnedBaseCore = false;
		disableDatcomFinWaveDrag = false;
		cdScale = 1.0;
		vd2RecoveryOverride = DEFAULT_VD2_RECOVERY;
		cpMaxScale = 1.0;
		baseDragAOverride = DEFAULT_BASE_DRAG_A;
		slenderBodyDecayEndOverride = DEFAULT_SLENDER_BODY_DECAY_END;
		atmosphericDensityScale = 1.0;
		forebodyViscousBaseDrag = DEFAULT_FOREBODY_VISCOUS_BASE_DRAG;
		finFrictionAtMacReynolds = DEFAULT_FIN_FRICTION_AT_MAC_REYNOLDS;
		slenderBodyPressureDrag = DEFAULT_SLENDER_BODY_PRESSURE_DRAG;
		railButtonBoundaryLayerImmersion = DEFAULT_RAIL_BUTTON_BL_IMMERSION;
		rasaeroLaunchSiteAtmosphere = DEFAULT_RASAERO_LAUNCH_SITE_ATMOSPHERE;
		skinTemperatureFriction = DEFAULT_SKIN_TEMPERATURE_FRICTION;
	}

	/** True iff any knob is away from its production default. */
	public static boolean anyActive() {
		return disableShockGeometry || disableVanDriestII
				|| disableK1Floor || disableFinnedBaseCore || disableDatcomFinWaveDrag
				|| cdScale != 1.0
				|| vd2RecoveryOverride != DEFAULT_VD2_RECOVERY
				|| cpMaxScale != 1.0
				|| baseDragAOverride != DEFAULT_BASE_DRAG_A
				|| slenderBodyDecayEndOverride != DEFAULT_SLENDER_BODY_DECAY_END
				|| atmosphericDensityScale != 1.0
				|| forebodyViscousBaseDrag != DEFAULT_FOREBODY_VISCOUS_BASE_DRAG
				|| finFrictionAtMacReynolds != DEFAULT_FIN_FRICTION_AT_MAC_REYNOLDS
				|| slenderBodyPressureDrag != DEFAULT_SLENDER_BODY_PRESSURE_DRAG
				|| railButtonBoundaryLayerImmersion != DEFAULT_RAIL_BUTTON_BL_IMMERSION
				|| rasaeroLaunchSiteAtmosphere != DEFAULT_RASAERO_LAUNCH_SITE_ATMOSPHERE
				|| skinTemperatureFriction != DEFAULT_SKIN_TEMPERATURE_FRICTION;
	}

	public static void setDisableShockGeometry(boolean value) {
		disableShockGeometry = value;
	}

	public static void setDisableVanDriestII(boolean value) {
		disableVanDriestII = value;
	}

	public static void setDisableK1Floor(boolean value) {
		disableK1Floor = value;
	}

	public static void setDisableFinnedBaseCore(boolean value) {
		disableFinnedBaseCore = value;
	}

	public static void setDisableDatcomFinWaveDrag(boolean value) {
		disableDatcomFinWaveDrag = value;
	}

	public static void setCdScale(double value) {
		cdScale = value;
	}

	public static void setVd2RecoveryOverride(double value) {
		vd2RecoveryOverride = value;
	}

	public static void setCpMaxScale(double value) {
		cpMaxScale = value;
	}

	public static void setBaseDragAOverride(double value) {
		baseDragAOverride = value;
	}

	public static void setSlenderBodyDecayEndOverride(double value) {
		slenderBodyDecayEndOverride = value;
	}

	public static void setAtmosphericDensityScale(double value) {
		atmosphericDensityScale = value;
	}

	public static void setForebodyViscousBaseDrag(boolean value) {
		forebodyViscousBaseDrag = value;
	}

	public static void setFinFrictionAtMacReynolds(boolean value) {
		finFrictionAtMacReynolds = value;
	}

	public static void setSlenderBodyPressureDrag(boolean value) {
		slenderBodyPressureDrag = value;
	}

	public static void setRailButtonBoundaryLayerImmersion(boolean value) {
		railButtonBoundaryLayerImmersion = value;
	}

	public static void setSkinTemperatureFriction(boolean value) {
		skinTemperatureFriction = value;
	}

	public static void setRasaeroLaunchSiteAtmosphere(boolean value) {
		rasaeroLaunchSiteAtmosphere = value;
	}
}
