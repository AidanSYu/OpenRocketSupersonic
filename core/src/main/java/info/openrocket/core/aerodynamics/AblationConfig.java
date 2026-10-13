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

	/** Disable Pitts-Nielsen-Kaattari fin-body interference (F_WB = F_BW = 1). */
	public static volatile boolean disablePNK = false;

	/** Disable Van Driest II compressible skin-friction transformation (use incompressible Cf). */
	public static volatile boolean disableVanDriestII = false;

	/** Disable Mach-blended K1 floor in {@code FinSetCalc.calculateFinCNa1}. */
	public static volatile boolean disableK1Floor = false;

	/** Disable corpus-anchored finned-body base augmentation. */
	public static volatile boolean disableFinnedBaseCore = false;

	/** Disable DATCOM 4.1.5.1 supersonic fin wave drag (returns 0). */
	public static volatile boolean disableDatcomFinWaveDrag = false;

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
		disablePNK = false;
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
	}

	/** True iff any knob is away from its production default. */
	public static boolean anyActive() {
		return disableShockGeometry || disablePNK || disableVanDriestII
				|| disableK1Floor || disableFinnedBaseCore || disableDatcomFinWaveDrag
				|| cdScale != 1.0
				|| vd2RecoveryOverride != DEFAULT_VD2_RECOVERY
				|| cpMaxScale != 1.0
				|| baseDragAOverride != DEFAULT_BASE_DRAG_A
				|| slenderBodyDecayEndOverride != DEFAULT_SLENDER_BODY_DECAY_END
				|| atmosphericDensityScale != 1.0;
	}

	public static void setDisableShockGeometry(boolean value) {
		disableShockGeometry = value;
	}

	public static void setDisablePNK(boolean value) {
		disablePNK = value;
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
}
