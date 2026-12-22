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

	// ---- Drag build-up model choices (2026-10) -------------------------------------------
	// Each is a physically motivated alternative whose production default is chosen by the
	// DEFAULT_* constant beside it; anyActive() compares against that constant, so flipping a
	// default is a one-line change and a knob away from it still raises ABLATION_ACTIVE.

	/**
	 * Production default of {@link #forebodyViscousBaseDrag}: body base drag below M 1.5 set by the
	 * viscous forebody drag (Hoerner 1965 Eq. 3-34, fins included), anchored to Hart's sting-free
	 * free flights (NACA RM L52E06), instead of the 0.12 + 0.13 M^2 curve times the finned-body
	 * augmentation. OFF by default: it reproduces Hart's finless and finned bases to 3% and 9%
	 * (the old model over-predicts the finned base by 60-110%), but it raises SimVReal MAE from
	 * 5.6% to 11.6%, so the corpus flights carry drag the external data do not support. See
	 * BaseDragForebodyViscousTest.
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
	 * corpus sites. Accuracy figures measured under that dense atmosphere are not valid; see
	 * SimVRealBenchmarkTest.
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

	/**
	 * Supersonic finned-body base drag from the fins' trailing-edge expansion (Love, NACA RM L53C02
	 * Figs. 33-34; BarrowmanDragCalculator.FINNED_BASE_TE_K) in place of the constant augmentation
	 * FINNED_BASE_K = 0.55 sized on the Basic Finner, whose blunt trailing edges are now charged as
	 * two-dimensional bases. It takes over across M 1.3-1.5; below, the subsonic augmentation
	 * switches apply. OFF by default: it reproduces Love's data and the Basic Finner (MAPE 8.3 %
	 * against 7.6 % with the constant sized on it) but raises SimVReal MAE 5.49 -> 6.38 %, mostly
	 * on the fin-can flights (Kinsel, Don't Debate This, Qu8k), where the constant and the fin-can
	 * sleeve scale have been standing in for drag the model does not otherwise carry.
	 */
	public static final boolean DEFAULT_FINNED_BASE_TRAILING_EDGE_LAW = false;
	/** See {@link #DEFAULT_FINNED_BASE_TRAILING_EDGE_LAW}. */
	public static volatile boolean finnedBaseTrailingEdgeLaw = DEFAULT_FINNED_BASE_TRAILING_EDGE_LAW;
	/** See {@link #DEFAULT_SKIN_TEMPERATURE_FRICTION}. */
	public static volatile boolean skinTemperatureFriction = DEFAULT_SKIN_TEMPERATURE_FRICTION;
	// ---- Corpus-sized constants (audit 2026-10; OFF by default since 2026-11) ------------
	// Each switch ON keeps a constant that an earlier version of the model sized against SimVReal
	// residuals (partly while the corpus flew 8-14% too dense air and compared barometric records as
	// geometric apogees). OFF falls back to the underlying law. All are OFF in production: refitted
	// inside leave-one-out cross-validation they give a held-out corpus MAE of 5.77% (6.14% leaving
	// out whole builder groups), no better than the 5.92% of the model with none of them, which
	// is fitted to nothing in the corpus; and sized on the nine development flights they made the
	// fifteen flights added later worse (MAE 5.65% with them, 3.71% without).
	// See paper/data/analysis/corpus_cross_validation/cv_summary.md.

	/**
	 * Production default of {@link #finnedBaseSubsonicAugmentation}: the finned-body base
	 * augmentation below M 1.3 (the generic 0.30 ramp to M 0.8 and 1.0 at M 1.3, and the rounded-fin
	 * and four-fin ramps on top). OFF: no augmentation up to M 1.3, smoothstep to the full factor at
	 * M 1.5. Hart's sting-free free flights (NACA RM L52E06, Figs. 7-8) show four fins at the base
	 * LOWERING the base drag from M 0.7 to 1.3 (23% subsonic, 10% at M 1.05-1.1); Hoerner (1965)
	 * p. 16-11 puts fin interference on the base pressure of straight bodies at about +-10%, either
	 * sign, and calls the fin pressure-field effect small for fins adjoining the base. Spahr &amp;
	 * Dickey (NACA TN 2360, cited by Hart and Hoerner) measured fins raising base suction at M 1.5
	 * and 2.0, where the augmentation is kept.
	 */
	public static final boolean DEFAULT_FINNED_BASE_SUBSONIC_AUGMENTATION = false;
	/** See {@link #DEFAULT_FINNED_BASE_SUBSONIC_AUGMENTATION}. */
	public static volatile boolean finnedBaseSubsonicAugmentation = DEFAULT_FINNED_BASE_SUBSONIC_AUGMENTATION;

	/**
	 * Production default of {@link #finnedBaseRoundedFinScale}: rounded fins scale the finned-base
	 * augmentation by 1.00 (0.70 on an expanding fin-can sleeve) instead of 0.55, handed back to 0.55
	 * over M 1.2-1.4. Sized on the SimVReal rounded-fin flights; Hart's fins (square
	 * section, rounded leading edge, RM L52E06 p. 3) are the rounded-fin case and lower the base drag.
	 */
	public static final boolean DEFAULT_FINNED_BASE_ROUNDED_FIN_SCALE = false;
	/** See {@link #DEFAULT_FINNED_BASE_ROUNDED_FIN_SCALE}. */
	public static volatile boolean finnedBaseRoundedFinScale = DEFAULT_FINNED_BASE_ROUNDED_FIN_SCALE;

	/**
	 * Production default of {@link #finnedBaseRoundedFinRamp}: the rounded-fin subsonic Mach ramp
	 * (0.95 at M 0.8, and a 1.15 low-subsonic boost between M 0.2 and 0.8). Sized on the SimVReal
	 * subsonic flights; no external source.
	 */
	public static final boolean DEFAULT_FINNED_BASE_ROUNDED_FIN_RAMP = false;
	/** See {@link #DEFAULT_FINNED_BASE_ROUNDED_FIN_RAMP}. */
	public static volatile boolean finnedBaseRoundedFinRamp = DEFAULT_FINNED_BASE_ROUNDED_FIN_RAMP;

	/**
	 * Production default of {@link #finnedBaseFourFinRamp}: the four-fin subsonic Mach ramp (0.38 at
	 * M 0.8 instead of 0.30). OFF: sized on the SimVReal subsonic flights, no external
	 * source, and contradicted by Hart's four-fin free flights (see
	 * {@link #DEFAULT_FINNED_BASE_SUBSONIC_AUGMENTATION}). SimVReal MAE 6.25% -> 6.18% alone.
	 */
	public static final boolean DEFAULT_FINNED_BASE_FOUR_FIN_RAMP = false;
	/** See {@link #DEFAULT_FINNED_BASE_FOUR_FIN_RAMP}. */
	public static volatile boolean finnedBaseFourFinRamp = DEFAULT_FINNED_BASE_FOUR_FIN_RAMP;

	/**
	 * Production default of {@link #finnedBaseSleeveScale}: four or more fins on an expanding
	 * fin-can sleeve scale the finned-base augmentation by 1.35 instead of 0.55, at every Mach. Sized
	 * on A-601 Kinsel; no external source.
	 */
	public static final boolean DEFAULT_FINNED_BASE_SLEEVE_SCALE = false;
	/** See {@link #DEFAULT_FINNED_BASE_SLEEVE_SCALE}. */
	public static volatile boolean finnedBaseSleeveScale = DEFAULT_FINNED_BASE_SLEEVE_SCALE;

	/**
	 * Production default of {@link #finnedBaseFinCountSaturation}: fin-count factor
	 * (1 - exp(-N/1.4)) normalised to 1 at N = 4, capped at 1.25, introduced so that 3-fin HPR
	 * airframes are not under-counted. OFF: the earlier N/4, capped at 1.5. Neither is externally sourced.
	 */
	public static final boolean DEFAULT_FINNED_BASE_FIN_COUNT_SATURATION = false;
	/** See {@link #DEFAULT_FINNED_BASE_FIN_COUNT_SATURATION}. */
	public static volatile boolean finnedBaseFinCountSaturation = DEFAULT_FINNED_BASE_FIN_COUNT_SATURATION;

	/**
	 * Production default of {@link #laminarRunHaircut}: friction of non-perfect-finish rockets times
	 * 1 - 0.6 min(f_lam, 0.05), with f_lam the Michel laminar run (cap chosen against the
	 * SimVReal benchmark overshoot cluster). OFF: fully turbulent, as upstream OpenRocket (Niskanen
	 * 2009, Sec. 3.4.1: a nose joint or a paint flaw above the 0.05 mm critical protrusion height at
	 * 60 m/s, Schlichting p. 348, trips the layer, "the boundary layer is assumed fully turbulent").
	 */
	public static final boolean DEFAULT_LAMINAR_RUN_HAIRCUT = false;
	/** See {@link #DEFAULT_LAMINAR_RUN_HAIRCUT}. */
	public static volatile boolean laminarRunHaircut = DEFAULT_LAMINAR_RUN_HAIRCUT;

	/**
	 * Production default of {@link #rasaeroSmoothAsOptimumPaint}: a RASAero "Smooth (Zero Roughness)"
	 * finish imports as Optimum paint (5 um), as an earlier version set it to make up a friction
	 * shortfall on every subsonic benchmark rocket. OFF: as published, zero
	 * roughness (RASAero II Users Manual p. 53, Table 1: equivalent sand roughness 0.0 in), i.e. the
	 * smooth-wall turbulent Cf, which is also upstream OpenRocket's mapping (MIRROR). Read on import.
	 * SimVReal MAE 6.25% -> 6.19% alone.
	 */
	public static final boolean DEFAULT_RASAERO_SMOOTH_AS_OPTIMUM_PAINT = false;
	/** See {@link #DEFAULT_RASAERO_SMOOTH_AS_OPTIMUM_PAINT}. */
	public static volatile boolean rasaeroSmoothAsOptimumPaint = DEFAULT_RASAERO_SMOOTH_AS_OPTIMUM_PAINT;

	/**
	 * Production default of {@link #twoDimensionalFinBaseDrag}: a blunt fin trailing edge is
	 * charged as a two-dimensional base ({@link TwoDimensionalBaseDrag}: Hoerner 1965 Eq. 3-39
	 * subsonically, Morrow &amp; Katz NACA TN 3548 transonically, Chapman NACA RM A51J25 and
	 * Report 1109 supersonically) instead of with the axisymmetric body-base coefficient. ON.
	 */
	public static final boolean DEFAULT_TWO_DIMENSIONAL_FIN_BASE_DRAG = true;
	/** See {@link #DEFAULT_TWO_DIMENSIONAL_FIN_BASE_DRAG}. */
	public static volatile boolean twoDimensionalFinBaseDrag = DEFAULT_TWO_DIMENSIONAL_FIN_BASE_DRAG;

	/**
	 * Production default of {@link #planformStationMach}: the fin sees the ShockGeometry surface
	 * Mach number carried out over its planform along the Mach lines with the axisymmetric
	 * r^(-1/2) decay and area-averaged ({@code FinSetCalc.planformStationMach}; Whitham 1952),
	 * instead of the station value at the root leading edge over the whole span. ON.
	 */
	public static final boolean DEFAULT_PLANFORM_STATION_MACH = true;
	/** See {@link #DEFAULT_PLANFORM_STATION_MACH}. */
	public static volatile boolean planformStationMach = DEFAULT_PLANFORM_STATION_MACH;

	/**
	 * Production default of {@link #finitePanelSupersonicLift}: the supersonic fin lift-curve
	 * slope is the linear-theory value of the finite trapezoidal panel pair
	 * ({@code SupersonicFinLift}: tip Mach-cone relief, subsonic-leading-edge lift and the
	 * slender-wing limit, as in DATCOM figures 4.1.3.2-56) instead of the two-dimensional
	 * Ackeret 4 / beta reduced only for a subsonic leading edge, and the transonic bridge
	 * (M 0.9-1.5) runs onto it without the universal-curve override
	 * ({@code FinSetCalc.applyTransonicSimilarity}). ON. Against the 2-D slope with the override:
	 * Arcas wind-tunnel CNa (NASA TN D-4014, M 1.8-4.63) 11.5 % to 5.0 % MAPE and CP 2.06 to
	 * 0.69 %L; Basic Finner range CNa (ADA636861) 7.6 % MAPE either way (gate 12 %) and its
	 * worst transonic single shot -21.2 % to -17.4 % (gate 25 %). The Basic Finner's fins end at
	 * the base and its supersonic body carry-over is the NACA Report 1307 no-afterbody value,
	 * 0.04-0.12 of the panel lift; Report 1307's own fins-at-the-base wind-tunnel combinations
	 * (Table II) support that value over the slender-body one ({@code
	 * NoAfterbodyCarryOverTest}).
	 */
	public static final boolean DEFAULT_FINITE_PANEL_SUPERSONIC_LIFT = true;
	/** See {@link #DEFAULT_FINITE_PANEL_SUPERSONIC_LIFT}. */
	public static volatile boolean finitePanelSupersonicLift = DEFAULT_FINITE_PANEL_SUPERSONIC_LIFT;

	/**
	 * Production default of {@link #secondOrderFinThicknessLift}: a fin section that opens from
	 * a sharp leading edge to a blunt trailing edge gains the second-order (Busemann) supersonic
	 * lift slope 4 K2 (t_TE - t_LE) / (2 c) ({@code FinSetCalc.supersonicCNa1}). ON. K2 is
	 * Busemann's ((gamma + 1) M^4 - 4 beta^2) / (2 beta^4); until 2026-10 it was Barrowman's
	 * half value, which gave half the shock-expansion thickness lift of the Basic Finner's
	 * wedge section ({@code BusemannThicknessLiftTest}).
	 */
	public static final boolean DEFAULT_SECOND_ORDER_FIN_THICKNESS_LIFT = true;
	/** See {@link #DEFAULT_SECOND_ORDER_FIN_THICKNESS_LIFT}. */
	public static volatile boolean secondOrderFinThicknessLift = DEFAULT_SECOND_ORDER_FIN_THICKNESS_LIFT;

	/**
	 * Production default of {@link #transonicFinLiftAnchor}: the transonic fin CNa bridge (cubic
	 * Hermite from Barrowman's value at M 0.9) ends where the section's transonic similarity
	 * parameter (M^2 - 1) / (t/c)^(2/3) reaches 2 (NACA Report 1253, Fig. 4) instead of at M 1.5,
	 * and the Busemann second-order thickness lift and cubic term are weighted out as the
	 * deflection approaches the shock-detachment angle, the convergence limit of the series
	 * ({@code FinSetCalc.supersonicAnchorMach}, {@code FinSetCalc.busemannSeriesWeight}). ON.
	 */
	public static final boolean DEFAULT_TRANSONIC_FIN_LIFT_ANCHOR = true;
	/** See {@link #DEFAULT_TRANSONIC_FIN_LIFT_ANCHOR}. */
	public static volatile boolean transonicFinLiftAnchor = DEFAULT_TRANSONIC_FIN_LIFT_ANCHOR;

	/**
	 * Production default of {@link #linearTheoryPitchDamping}: from M 1.1 the pitch damping
	 * derivative is supersonic linear theory instead of the strip sum with the heuristic
	 * Cm_alpha-dot = 0.4 Cmq. Fins add the chord-scale pitch-rate and angle-of-attack-rate
	 * (lift-lag) terms of the finite panel ({@code SupersonicFinDamping}, which reproduces
	 * Harmon's rectangular-wing derivatives, NACA Report 925), bodies the slender-body
	 * apparent-mass term in both Cmq and Cm_alpha-dot (Munk; Bryson 1953; Tobak &amp; Wehrend,
	 * NACA TN 3788). It is blended in over M 0.8-1.1 ({@code BarrowmanStabilityCalculator}).
	 * ON. Basic Finner range data (ADA636861 Tables VII-IX) 34.3 % to about 20 % MAPE; planar
	 * pitching CFD of the ANF (Bhagwandin &amp; Sahu, ARL-TR-6725) see BhagwandinSahuCmqComparatorTest.
	 */
	public static final boolean DEFAULT_LINEAR_THEORY_PITCH_DAMPING = true;
	/** See {@link #DEFAULT_LINEAR_THEORY_PITCH_DAMPING}. */
	public static volatile boolean linearTheoryPitchDamping = DEFAULT_LINEAR_THEORY_PITCH_DAMPING;

	/**
	 * Production default of {@link #transonicFinWaveDrag}: the fin thickness wave drag between the
	 * onset of the drag rise and M 1.2 follows the transonic similarity rule (DATCOM 4.1.5.1-B,
	 * Fig. 4.1.5.1-29; NACA Report 1253) and reaches linear theory's sonic limit at M = 1
	 * ({@code FinSetCalc.transonicWaveDragPlanformCD}). OFF restores the earlier cubic Hermite from
	 * zero at M 0.9 to the linear-theory value at M 1.2.
	 */
	public static final boolean DEFAULT_TRANSONIC_FIN_WAVE_DRAG = true;
	/** See {@link #DEFAULT_TRANSONIC_FIN_WAVE_DRAG}. */
	public static volatile boolean transonicFinWaveDrag = DEFAULT_TRANSONIC_FIN_WAVE_DRAG;

	/**
	 * Production default of {@link #finWaveDragAreaRule}: the supersonic thickness wave drag of a
	 * fin is the linear-theory drag of its actual planform and section by the supersonic area rule
	 * (Hayes 1947; the theory of ARC C.P. 313's charts), with the edge-sonic kinks averaged over the
	 * band where the linearisation fails ({@code barrowman.FinThicknessWaveDrag}). OFF restores the
	 * simple-sweep estimate K (t/c)^2 g(beta cot Lambda_LE) / beta.
	 */
	public static final boolean DEFAULT_FIN_WAVE_DRAG_AREA_RULE = true;
	/** See {@link #DEFAULT_FIN_WAVE_DRAG_AREA_RULE}. */
	public static volatile boolean finWaveDragAreaRule = DEFAULT_FIN_WAVE_DRAG_AREA_RULE;

	/**
	 * Production default of {@link #subsonicEdgeWedgeFaceDrag}: a HEXAGONAL fin's leading-edge wedge
	 * behind a subsonic leading edge (M cos(Lambda_LE) &lt; 1) carries the modified-Newtonian pressure
	 * drag of its face in the edge-normal plane, Cp_max(M_n) sin^2(theta_n) cos^2(Lambda_LE), less the
	 * nonlinear edge drag the area rule's edge-sonic averaging already carries (NACA Report 1238,
	 * NACA RM L55D13). OFF restores the area-rule leading-edge share alone.
	 */
	public static final boolean DEFAULT_SUBSONIC_EDGE_WEDGE_FACE_DRAG = true;
	/** See {@link #DEFAULT_SUBSONIC_EDGE_WEDGE_FACE_DRAG}. */
	public static volatile boolean subsonicEdgeWedgeFaceDrag = DEFAULT_SUBSONIC_EDGE_WEDGE_FACE_DRAG;

	/**
	 * Production default of {@link #finWaveDragAttachmentBand}: the area rule's edge-sonic averaging
	 * ({@code barrowman.FinThicknessWaveDrag}) treats a leading edge as nonlinear from the transonic band
	 * up to the Mach number at which its normal-plane wedge can carry an attached shock (NACA Report 1135),
	 * as E.S. Love found for thick delta wings (NACA Report 1238, p. 7), and its averaging window may span
	 * the whole band down to M = 1. OFF restores the transonic band alone and a window of at most half of
	 * beta.
	 */
	public static final boolean DEFAULT_FIN_WAVE_DRAG_ATTACHMENT_BAND = true;
	/** See {@link #DEFAULT_FIN_WAVE_DRAG_ATTACHMENT_BAND}. */
	public static volatile boolean finWaveDragAttachmentBand = DEFAULT_FIN_WAVE_DRAG_ATTACHMENT_BAND;

	/**
	 * Production default of {@link #finLeadingEdgeCapNormalMach}: the bound on a HEXAGONAL fin's
	 * leading-edge wedge drag, the square-edge stagnation value Cp_stag cos^2(Lambda_LE), takes Cp_stag at
	 * the edge-normal Mach number M cos(Lambda_LE) (independence principle, R.T. Jones, NACA Report 863),
	 * as the fin's other swept leading-edge terms do. OFF (Cp_stag at the freestream Mach number): the
	 * independence principle is exact for inviscid flow past an infinite swept edge, but no measured
	 * drag of thin swept bevel strips at M_n 0.8-1.4 confirms or contradicts the bound, and ON raises
	 * SimVReal MAE 5.47% -> 5.57% (A-601 Kinsel +2 points).
	 */
	public static final boolean DEFAULT_FIN_LEADING_EDGE_CAP_NORMAL_MACH = false;
	/** See {@link #DEFAULT_FIN_LEADING_EDGE_CAP_NORMAL_MACH}. */
	public static volatile boolean finLeadingEdgeCapNormalMach = DEFAULT_FIN_LEADING_EDGE_CAP_NORMAL_MACH;

	/**
	 * Production default of {@link #afterbodyWaveDrag}: a contracting transition with attached
	 * flow carries wave drag from linearized supersonic theory (DATCOM 4.2.3.1 Method 1), developed
	 * through the transonic range by DATCOM Figs. 4.2.3.1-25 and -26
	 * ({@code barrowman.AfterbodyWaveDrag}). OFF restores upstream's zero pressure drag for
	 * boattails of fineness 3 or more.
	 */
	public static final boolean DEFAULT_AFTERBODY_WAVE_DRAG = true;
	/** See {@link #DEFAULT_AFTERBODY_WAVE_DRAG}. */
	public static volatile boolean afterbodyWaveDrag = DEFAULT_AFTERBODY_WAVE_DRAG;

	/**
	 * Production default of {@link #airfoilNoseRadius}: above M 0.8 a round-nosed AIRFOIL fin whose
	 * leading-edge radius is not stated carries the modified-Newtonian drag of a nose of the NACA
	 * four-digit radius 1.1019 (t/c)^2 c (Abbott and von Doenhoff, Sec. 6.4) instead of upstream's
	 * cylinder of diameter t. Against NACA RM L9L16 (two-dimensional 65-009 pressure drag, M 1.62-2.40)
	 * upstream's cylinder is 2.7-2.9 times the measured drag, this law -3 to +11 %
	 * (FinSetCalc.airfoilLeadingEdgeCD, AirfoilRoundNoseDragTest). OFF keeps upstream's cylinder at
	 * every Mach number.
	 * <p>
	 * Off in production because the sounding corpus fails with it: SimVReal has no AIRFOIL fins and
	 * does not move, but the Nike booster, Apache, Cajun and Deacon fins of SoundingRocketCorpusV2 are
	 * AIRFOIL only because no source gives their section, and they lose most of their leading-edge
	 * drag (Nike-Apache 1965 flights +9 to +21 %, Nike-Apache 14.210 GI 8.3 -> 21.0 % against the 20 %
	 * ceiling, Nike-Cajun UM 16.8 -> 48.0 %). Those fins are not subsonic airfoils: NACA RM L57D26
	 * (pp. 4, 9-10) describes the Cajun's as blunt edges capped with Inconel against heating, and the
	 * Apache's carry steel leading-edge cuffs (NASA X-721-66-568).
	 */
	public static final boolean DEFAULT_AIRFOIL_NOSE_RADIUS = false;
	/** See {@link #DEFAULT_AIRFOIL_NOSE_RADIUS}. */
	public static volatile boolean airfoilNoseRadius = DEFAULT_AIRFOIL_NOSE_RADIUS;

	/**
	 * Production default of {@link #roundedFinPlateSection}: a ROUNDED fin is a plate with
	 * half-round edges, so its only forward-facing surface is the round leading edge (upstream's
	 * cylinder term) and it carries no thickness wave drag: flat faces parallel to the stream carry no
	 * axial force. Holder and Chinneck's semicircular plate edge (Hoerner, Fluid-Dynamic Drag, p. 16-17
	 * Fig. 22) has the drag of upstream's cylinder within 4 % at M 1.4 and 1.8 on its own. OFF also
	 * charges it the biconvex-arc wave drag of an AIRFOIL of the same t/c. SimVReal MAE 5.47 -> 5.46 %
	 * (Raven +7.4 -> +7.7, Rabia -5.7 -> -5.4, Torrent -6.4 -> -6.1).
	 */
	public static final boolean DEFAULT_ROUNDED_FIN_PLATE_SECTION = true;
	/** See {@link #DEFAULT_ROUNDED_FIN_PLATE_SECTION}. */
	public static volatile boolean roundedFinPlateSection = DEFAULT_ROUNDED_FIN_PLATE_SECTION;

	/**
	 * Production default of {@link #thrustCurveSeaLevelReference}: the pressure-thrust correction
	 * (p_ref - p_amb) A_e takes a thrust curve as measured at sea-level standard pressure, 101325 Pa
	 * (as RASAero II does: Users Manual, p. 93), not at the launch site's pressure. Off in production:
	 * a curve holds the pressure thrust at its own test stand's pressure, which motor files do not
	 * record, and on SimVReal ON raises MAE 5.47 -> 6.01 % (above the 5.75 % gate): every flight with
	 * a stated nozzle exit flies higher, the supersonic ones from Black Rock most (AeroPac 104K +3.6 ->
	 * +8.8, Qu8k +10.5 -> +15.5, Proteus 6 +3.3 -> +7.2, Kinsel +13.1 -> +15.6).
	 */
	public static final boolean DEFAULT_THRUST_CURVE_SEA_LEVEL_REFERENCE = false;
	/** See {@link #DEFAULT_THRUST_CURVE_SEA_LEVEL_REFERENCE}. */
	public static volatile boolean thrustCurveSeaLevelReference = DEFAULT_THRUST_CURVE_SEA_LEVEL_REFERENCE;

	// ---- Corpus-sized constant values (cross-validation knobs, 2026-11) ------------------------
	// The values of the corpus-sized constants that are on in production, exposed so that
	// CorpusCrossValidationCampaignTest can refit them inside each cross-validation fold. The
	// defaults are the production values; any other value raises ABLATION_ACTIVE.

	/** Production value of {@link #roundedFinnedBaseK} (BarrowmanDragCalculator.ROUNDED_FINNED_BASE_K). */
	public static final double DEFAULT_ROUNDED_FINNED_BASE_K = 1.00;
	/** Finned-base scale of rounded fins below M 1.2 (switch {@link #finnedBaseRoundedFinScale}). */
	public static volatile double roundedFinnedBaseK = DEFAULT_ROUNDED_FINNED_BASE_K;

	/** Production value of {@link #finCanSleeveBaseK} (BarrowmanDragCalculator.FIN_CAN_SLEEVE_BASE_K). */
	public static final double DEFAULT_FIN_CAN_SLEEVE_BASE_K = 1.35;
	/** Finned-base scale of four or more fins on an expanding sleeve (switch {@link #finnedBaseSleeveScale}). */
	public static volatile double finCanSleeveBaseK = DEFAULT_FIN_CAN_SLEEVE_BASE_K;

	/** Production value of {@link #subsonicFinnedBaseLevel}: the generic finned-base Mach factor at M 0.8. */
	public static final double DEFAULT_SUBSONIC_FINNED_BASE_LEVEL = 0.30;
	/** Generic finned-base Mach factor at M 0.8 (switch {@link #finnedBaseSubsonicAugmentation}). */
	public static volatile double subsonicFinnedBaseLevel = DEFAULT_SUBSONIC_FINNED_BASE_LEVEL;

	/** Production value of {@link #roundedFinRampLevel}: the rounded-fin Mach factor at M 0.8. */
	public static final double DEFAULT_ROUNDED_FIN_RAMP_LEVEL = 0.95;
	/** Rounded-fin Mach factor at M 0.8 (switch {@link #finnedBaseRoundedFinRamp}). */
	public static volatile double roundedFinRampLevel = DEFAULT_ROUNDED_FIN_RAMP_LEVEL;

	/** Production value of {@link #roundedFinLowSubsonicBoost}. */
	public static final double DEFAULT_ROUNDED_FIN_LOW_SUBSONIC_BOOST = 1.15;
	/** Peak of the rounded-fin low-subsonic Mach factor (switch {@link #finnedBaseRoundedFinRamp}). */
	public static volatile double roundedFinLowSubsonicBoost = DEFAULT_ROUNDED_FIN_LOW_SUBSONIC_BOOST;

	/** Production value of {@link #laminarHaircutCoefficient}: friction times 1 - c min(f_lam, 0.05). */
	public static final double DEFAULT_LAMINAR_HAIRCUT_COEFFICIENT = 0.6;
	/** Coefficient c of the laminar-run haircut (switch {@link #laminarRunHaircut}). */
	public static volatile double laminarHaircutCoefficient = DEFAULT_LAMINAR_HAIRCUT_COEFFICIENT;

	/** Scale on the total skin-friction drag (component-sensitivity studies). */
	public static volatile double frictionCdScale = 1.0;
	/** Scale on the pressure (wave and nose) drag of body components: nose cones, tubes, transitions, protuberances. */
	public static volatile double bodyPressureCdScale = 1.0;
	/** Scale on the pressure drag of fin sets (thickness wave drag, edge and face drag). */
	public static volatile double finPressureCdScale = 1.0;
	/**
	 * Production default of {@link #exponentialBasePressure}: the supersonic turbulent base pressure of a
	 * cylindrical body follows p_b / p_inf = exp(-a (M - M0)) above M 1.5
	 * ({@code BarrowmanDragCalculator.turbulentBaseCD}), fitted to the 33 measured points at M 1.45-3.85 of
	 * Love, NACA RM L53C02 Fig. 21, instead of 0.064 + 0.186 / M^2, which lies 30 % below those points at
	 * M 2 and crosses the vacuum limit at M 4.4. ON. Held-out NACA TN 3393 points (M 2.73-4.48): mean
	 * |error| 3.5 % against 16.4 %.
	 */
	public static final boolean DEFAULT_EXPONENTIAL_BASE_PRESSURE = true;
	/** See {@link #DEFAULT_EXPONENTIAL_BASE_PRESSURE}. */
	public static volatile boolean exponentialBasePressure = DEFAULT_EXPONENTIAL_BASE_PRESSURE;

	/**
	 * Production default of {@link #boattailWakeClosure}: above M 1.5 the base pressure behind a boattail
	 * comes from the closure angle of the near wake ({@code BoattailBasePressure}: the corner turn of a
	 * cylinder's base flow less the boattail angle, from the local flow) instead of the Mach-independent
	 * Viswanath factor, which stays in use below M 1.3. ON. No constant of its own; 25 measured points of
	 * NACA RM L53C02 Figs. 23-26 and the RM-10 decide between them ({@code BoattailBasePressureTest}).
	 */
	public static final boolean DEFAULT_BOATTAIL_WAKE_CLOSURE = true;
	/** See {@link #DEFAULT_BOATTAIL_WAKE_CLOSURE}. */
	public static volatile boolean boattailWakeClosure = DEFAULT_BOATTAIL_WAKE_CLOSURE;

	/**
	 * Production default of {@link #eulerNoseDrag}: nose-cone pressure drag above M 0.8 comes from a table of
	 * Euler solutions ({@code NoseWaveDragTable}) instead of TR-R-100 data extrapolated in fineness,
	 * shock-expansion and Newtonian theory. Subsonic drag up to M 0.8 is unchanged. ON.
	 */
	public static final boolean DEFAULT_EULER_NOSE_DRAG = true;
	/** See {@link #DEFAULT_EULER_NOSE_DRAG}. */
	public static volatile boolean eulerNoseDrag = DEFAULT_EULER_NOSE_DRAG;

	/**
	 * Production default of {@link #eulerBoattailDrag}: the linear-theory wave drag of a boattail is replaced
	 * by Euler solutions ({@code BoattailWaveDragTable}; linear theory misses most of the drag of a short one
	 * and keeps only the interference of the forebody), and supersonic flow is attached up to 15 deg instead of 9.5 deg. ON.
	 */
	public static final boolean DEFAULT_EULER_BOATTAIL_DRAG = true;
	/** See {@link #DEFAULT_EULER_BOATTAIL_DRAG}. */
	public static volatile boolean eulerBoattailDrag = DEFAULT_EULER_BOATTAIL_DRAG;

	/** Scale on the total base drag. */
	public static volatile double baseCdScale = 1.0;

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
		frictionCdScale = 1.0;
		bodyPressureCdScale = 1.0;
		finPressureCdScale = 1.0;
		baseCdScale = 1.0;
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
		finnedBaseTrailingEdgeLaw = DEFAULT_FINNED_BASE_TRAILING_EDGE_LAW;
		finnedBaseSubsonicAugmentation = DEFAULT_FINNED_BASE_SUBSONIC_AUGMENTATION;
		finnedBaseRoundedFinScale = DEFAULT_FINNED_BASE_ROUNDED_FIN_SCALE;
		finnedBaseRoundedFinRamp = DEFAULT_FINNED_BASE_ROUNDED_FIN_RAMP;
		finnedBaseFourFinRamp = DEFAULT_FINNED_BASE_FOUR_FIN_RAMP;
		finnedBaseSleeveScale = DEFAULT_FINNED_BASE_SLEEVE_SCALE;
		finnedBaseFinCountSaturation = DEFAULT_FINNED_BASE_FIN_COUNT_SATURATION;
		laminarRunHaircut = DEFAULT_LAMINAR_RUN_HAIRCUT;
		exponentialBasePressure = DEFAULT_EXPONENTIAL_BASE_PRESSURE;
		eulerNoseDrag = DEFAULT_EULER_NOSE_DRAG;
		eulerBoattailDrag = DEFAULT_EULER_BOATTAIL_DRAG;
		boattailWakeClosure = DEFAULT_BOATTAIL_WAKE_CLOSURE;
		rasaeroSmoothAsOptimumPaint = DEFAULT_RASAERO_SMOOTH_AS_OPTIMUM_PAINT;
		twoDimensionalFinBaseDrag = DEFAULT_TWO_DIMENSIONAL_FIN_BASE_DRAG;
		planformStationMach = DEFAULT_PLANFORM_STATION_MACH;
		finitePanelSupersonicLift = DEFAULT_FINITE_PANEL_SUPERSONIC_LIFT;
		secondOrderFinThicknessLift = DEFAULT_SECOND_ORDER_FIN_THICKNESS_LIFT;
		linearTheoryPitchDamping = DEFAULT_LINEAR_THEORY_PITCH_DAMPING;
		transonicFinLiftAnchor = DEFAULT_TRANSONIC_FIN_LIFT_ANCHOR;
		transonicFinWaveDrag = DEFAULT_TRANSONIC_FIN_WAVE_DRAG;
		afterbodyWaveDrag = DEFAULT_AFTERBODY_WAVE_DRAG;
		finWaveDragAreaRule = DEFAULT_FIN_WAVE_DRAG_AREA_RULE;
		subsonicEdgeWedgeFaceDrag = DEFAULT_SUBSONIC_EDGE_WEDGE_FACE_DRAG;
		finWaveDragAttachmentBand = DEFAULT_FIN_WAVE_DRAG_ATTACHMENT_BAND;
		finLeadingEdgeCapNormalMach = DEFAULT_FIN_LEADING_EDGE_CAP_NORMAL_MACH;
		airfoilNoseRadius = DEFAULT_AIRFOIL_NOSE_RADIUS;
		roundedFinPlateSection = DEFAULT_ROUNDED_FIN_PLATE_SECTION;
		thrustCurveSeaLevelReference = DEFAULT_THRUST_CURVE_SEA_LEVEL_REFERENCE;
		roundedFinnedBaseK = DEFAULT_ROUNDED_FINNED_BASE_K;
		finCanSleeveBaseK = DEFAULT_FIN_CAN_SLEEVE_BASE_K;
		subsonicFinnedBaseLevel = DEFAULT_SUBSONIC_FINNED_BASE_LEVEL;
		roundedFinRampLevel = DEFAULT_ROUNDED_FIN_RAMP_LEVEL;
		roundedFinLowSubsonicBoost = DEFAULT_ROUNDED_FIN_LOW_SUBSONIC_BOOST;
		laminarHaircutCoefficient = DEFAULT_LAMINAR_HAIRCUT_COEFFICIENT;
	}

	/** True iff any knob is away from its production default. */
	public static boolean anyActive() {
		return disableShockGeometry || disableVanDriestII
				|| disableK1Floor || disableFinnedBaseCore || disableDatcomFinWaveDrag
				|| cdScale != 1.0
				|| frictionCdScale != 1.0 || bodyPressureCdScale != 1.0
				|| finPressureCdScale != 1.0 || baseCdScale != 1.0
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
				|| skinTemperatureFriction != DEFAULT_SKIN_TEMPERATURE_FRICTION
				|| finnedBaseTrailingEdgeLaw != DEFAULT_FINNED_BASE_TRAILING_EDGE_LAW
				|| finnedBaseSubsonicAugmentation != DEFAULT_FINNED_BASE_SUBSONIC_AUGMENTATION
				|| finnedBaseRoundedFinScale != DEFAULT_FINNED_BASE_ROUNDED_FIN_SCALE
				|| finnedBaseRoundedFinRamp != DEFAULT_FINNED_BASE_ROUNDED_FIN_RAMP
				|| finnedBaseFourFinRamp != DEFAULT_FINNED_BASE_FOUR_FIN_RAMP
				|| finnedBaseSleeveScale != DEFAULT_FINNED_BASE_SLEEVE_SCALE
				|| finnedBaseFinCountSaturation != DEFAULT_FINNED_BASE_FIN_COUNT_SATURATION
				|| laminarRunHaircut != DEFAULT_LAMINAR_RUN_HAIRCUT
				|| exponentialBasePressure != DEFAULT_EXPONENTIAL_BASE_PRESSURE
				|| eulerNoseDrag != DEFAULT_EULER_NOSE_DRAG
				|| eulerBoattailDrag != DEFAULT_EULER_BOATTAIL_DRAG
				|| boattailWakeClosure != DEFAULT_BOATTAIL_WAKE_CLOSURE
				|| rasaeroSmoothAsOptimumPaint != DEFAULT_RASAERO_SMOOTH_AS_OPTIMUM_PAINT
				|| twoDimensionalFinBaseDrag != DEFAULT_TWO_DIMENSIONAL_FIN_BASE_DRAG
				|| planformStationMach != DEFAULT_PLANFORM_STATION_MACH
				|| finitePanelSupersonicLift != DEFAULT_FINITE_PANEL_SUPERSONIC_LIFT
				|| secondOrderFinThicknessLift != DEFAULT_SECOND_ORDER_FIN_THICKNESS_LIFT
				|| linearTheoryPitchDamping != DEFAULT_LINEAR_THEORY_PITCH_DAMPING
				|| transonicFinLiftAnchor != DEFAULT_TRANSONIC_FIN_LIFT_ANCHOR
				|| transonicFinWaveDrag != DEFAULT_TRANSONIC_FIN_WAVE_DRAG
				|| afterbodyWaveDrag != DEFAULT_AFTERBODY_WAVE_DRAG
				|| finWaveDragAreaRule != DEFAULT_FIN_WAVE_DRAG_AREA_RULE
				|| subsonicEdgeWedgeFaceDrag != DEFAULT_SUBSONIC_EDGE_WEDGE_FACE_DRAG
				|| finWaveDragAttachmentBand != DEFAULT_FIN_WAVE_DRAG_ATTACHMENT_BAND
				|| finLeadingEdgeCapNormalMach != DEFAULT_FIN_LEADING_EDGE_CAP_NORMAL_MACH
				|| airfoilNoseRadius != DEFAULT_AIRFOIL_NOSE_RADIUS
				|| roundedFinPlateSection != DEFAULT_ROUNDED_FIN_PLATE_SECTION
				|| thrustCurveSeaLevelReference != DEFAULT_THRUST_CURVE_SEA_LEVEL_REFERENCE
				|| roundedFinnedBaseK != DEFAULT_ROUNDED_FINNED_BASE_K
				|| finCanSleeveBaseK != DEFAULT_FIN_CAN_SLEEVE_BASE_K
				|| subsonicFinnedBaseLevel != DEFAULT_SUBSONIC_FINNED_BASE_LEVEL
				|| roundedFinRampLevel != DEFAULT_ROUNDED_FIN_RAMP_LEVEL
				|| roundedFinLowSubsonicBoost != DEFAULT_ROUNDED_FIN_LOW_SUBSONIC_BOOST
				|| laminarHaircutCoefficient != DEFAULT_LAMINAR_HAIRCUT_COEFFICIENT;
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

	public static void setFinnedBaseTrailingEdgeLaw(boolean value) {
		finnedBaseTrailingEdgeLaw = value;
	}

	public static void setSkinTemperatureFriction(boolean value) {
		skinTemperatureFriction = value;
	}

	public static void setRasaeroLaunchSiteAtmosphere(boolean value) {
		rasaeroLaunchSiteAtmosphere = value;
	}

	public static void setTwoDimensionalFinBaseDrag(boolean value) {
		twoDimensionalFinBaseDrag = value;
	}

	public static void setTransonicFinWaveDrag(boolean value) {
		transonicFinWaveDrag = value;
	}

	public static void setAfterbodyWaveDrag(boolean value) {
		afterbodyWaveDrag = value;
	}
}
