package info.openrocket.core.compare;

/**
 * Public reference data of OpenRocket Plus's aerodynamic benchmark tests, transcribed verbatim
 * from those tests and from the repository's paper/data/csv files (so both programs read
 * identical numbers). Each block names the OpenRocket Plus test and source it comes from.
 */
final class AeroReferenceData {

	private AeroReferenceData() {
	}

	/** BasicFinnerDragBenchmarkTest: ADA636861 multiple-fit CX0, {Mach, CX0}. */
	static final double[][] BASIC_FINNER_CX0 = {
			{ 1.077, 0.863 }, { 1.293, 0.731 }, { 1.832, 0.585 }, { 2.375, 0.484 },
			{ 2.718, 0.435 }, { 3.147, 0.373 }, { 3.734, 0.309 }, { 4.300, 0.271 },
	};

	/** StaticMarginReferenceData.BASIC_FINNER_RANGE: ADA636861 Table IX CNa per rad, {Mach, CNa}. */
	static final double[][] BASIC_FINNER_RANGE_CNA = {
			{ 1.077, 18.47 }, { 1.293, 18.27 }, { 1.832, 11.78 }, { 2.375, 10.52 },
			{ 2.718, 9.01 }, { 3.147, 8.69 }, { 3.734, 8.32 }, { 4.300, 7.74 },
	};

	/** StaticMarginReferenceData.BASIC_FINNER_RANGE_MEAN_SQUARED_YAW (deg^2). */
	static final double[] BASIC_FINNER_RANGE_DBSQ = { 0.9, 1.5, 0.7, 1.0, 1.9, 1.3, 10.1, 10.2 };

	/** StaticMarginReferenceData.BASIC_FINNER_TRANSONIC_SHOTS: {Mach, CNa}. */
	static final double[][] BASIC_FINNER_TRANSONIC_SHOTS = {
			{ 1.056, 18.73 }, { 1.058, 18.02 }, { 1.116, 18.50 }, { 1.254, 18.81 }, { 1.332, 16.29 }, { 1.377, 16.37 },
	};

	/** paper/data/csv/ada636861_basic_finner_cmq.csv: shot, mach, cmq, table, dbsq, quality. */
	static final String[][] BASIC_FINNER_CMQ = {
			{ "DA95022010", "1.056", "-319.4", "VII", "0.4", "ok" },
			{ "DA95022219", "1.057", "-333.3", "VII", "2.1", "ok" },
			{ "DA95022230", "1.116", "-289.2", "VII", "0.1", "ok" },
			{ "DA95030613", "1.254", "-416.1", "VII", "2.4", "ok" },
			{ "DA95022009", "1.332", "-475.1", "VII", "0.7", "ok" },
			{ "DA95030622", "1.380", "418.7", "VII", "17.9", "outlier" },
			{ "DA95021318", "1.799", "-331.7", "VII", "0.5", "ok" },
			{ "DA95021529", "1.846", "-277.2", "VII", "0.6", "ok" },
			{ "DA95021308", "1.850", "-330.3", "VII", "0.9", "ok" },
			{ "DA95021328", "2.348", "-338.2", "VII", "0.3", "ok" },
			{ "DA95020907", "2.364", "-360.2", "VII", "0.4", "ok" },
			{ "DA95021317", "2.413", "-278.8", "VII", "2.0", "ok" },
			{ "DA95020927", "2.663", "-307.3", "VII", "3.4", "ok" },
			{ "DA95020906", "2.741", "-242.1", "VII", "1.9", "ok" },
			{ "DA95020916", "2.749", "-89.7", "VII", "0.1", "outlier" },
			{ "DA95030603", "2.969", "-319.3", "VII", "0.1", "ok" },
			{ "DA95022205", "2.970", "-250.8", "VII", "1.6", "ok" },
			{ "DA95022215", "3.312", "-263.6", "VII", "2.8", "ok" },
			{ "DA95022726", "3.337", "-205.7", "VII", "0.4", "ok" },
			{ "DA95022702", "3.681", "-209.0", "VII", "8.0", "low_confidence" },
			{ "DA95030121", "3.741", "-244.4", "VII", "17.0", "low_confidence" },
			{ "DA95022712", "3.774", "-228.2", "VII", "4.7", "ok" },
			{ "DA95031523", "4.127", "-195.3", "VII", "2.6", "ok" },
			{ "DA95030101", "4.422", "-261.0", "VII", "45.3", "low_confidence" },
			{ "DA95030111", "4.471", "-214.1", "VII", "16.3", "low_confidence" },
			{ "DA95022010", "1.056", "-332.0", "VIII", "0.4", "ok" },
			{ "DA95022219", "1.058", "-349.6", "VIII", "2.0", "ok" },
			{ "DA95022230", "1.116", "-320.0", "VIII", "0.1", "ok" },
			{ "DA95030613", "1.254", "-386.0", "VIII", "2.3", "ok" },
			{ "DA95022009", "1.332", "-505.5", "VIII", "0.8", "ok" },
			{ "DA95030622", "1.377", "-500.0", "VIII", "15.8", "low_confidence" },
			{ "DA95021318", "1.799", "-385.8", "VIII", "0.6", "ok" },
			{ "DA95021529", "1.846", "-370.0", "VIII", "0.6", "ok" },
			{ "DA95021308", "1.850", "-416.3", "VIII", "1.0", "ok" },
			{ "DA95021328", "2.348", "-294.8", "VIII", "0.4", "ok" },
			{ "DA95020907", "2.364", "-330.0", "VIII", "0.5", "ok" },
			{ "DA95021317", "2.414", "-298.6", "VIII", "2.1", "ok" },
			{ "DA95020927", "2.663", "-397.9", "VIII", "3.7", "ok" },
			{ "DA95020906", "2.741", "-254.3", "VIII", "2.1", "ok" },
			{ "DA95020916", "2.749", "-300.0", "VIII", "0.0", "ok" },
			{ "DA95030603", "2.969", "-250.0", "VIII", "0.1", "ok" },
			{ "DA95022205", "2.970", "-275.4", "VIII", "1.7", "ok" },
			{ "DA95022215", "3.312", "-231.9", "VIII", "3.0", "ok" },
			{ "DA95022726", "3.338", "-250.0", "VIII", "0.4", "ok" },
			{ "DA95022702", "3.682", "-210.7", "VIII", "8.5", "low_confidence" },
			{ "DA95030121", "3.745", "-277.1", "VIII", "17.6", "low_confidence" },
			{ "DA95022712", "3.775", "-204.7", "VIII", "5.0", "ok" },
			{ "DA95031523", "4.127", "-152.4", "VIII", "2.7", "ok" },
			{ "DA95030101", "4.425", "-155.4", "VIII", "46.6", "low_confidence" },
			{ "DA95030111", "4.473", "-247.2", "VIII", "17.7", "low_confidence" },
			{ "GROUP1", "1.077", "-322.4", "IX", "0.9", "ok" },
			{ "GROUP2", "1.293", "-487.4", "IX", "1.5", "ok" },
			{ "GROUP3", "1.832", "-377.7", "IX", "0.7", "ok" },
			{ "GROUP4", "2.375", "-306.5", "IX", "1.0", "ok" },
			{ "GROUP5", "2.718", "-335.5", "IX", "1.9", "ok" },
			{ "GROUP6", "3.147", "-260.1", "IX", "1.3", "ok" },
			{ "GROUP7", "3.734", "-239.8", "IX", "10.1", "ok" },
			{ "GROUP8", "4.300", "-247.0", "IX", "10.2", "ok" },
	};

	/** paper/data/csv/bhagwandin_sahu_2013_anf_aff_cmq.csv (fin cant 0): geometry, method, mach, pdm. */
	static final String[][] ARL_TR_6725 = {
			{ "ANF", "planar_pitching", "0.50", "-427.81" },
			{ "ANF", "planar_pitching", "0.77", "-480.28" },
			{ "ANF", "planar_pitching", "0.93", "-494.30" },
			{ "ANF", "planar_pitching", "1.08", "-478.35" },
			{ "ANF", "planar_pitching", "1.11", "-454.43" },
			{ "ANF", "planar_pitching", "1.29", "-440.19" },
			{ "ANF", "planar_pitching", "1.50", "-419.52" },
			{ "ANF", "planar_pitching", "2.00", "-341.93" },
			{ "ANF", "planar_pitching", "2.50", "-288.89" },
			{ "ANF", "planar_pitching", "3.00", "-249.34" },
			{ "ANF", "planar_pitching", "3.50", "-219.92" },
			{ "ANF", "planar_pitching", "4.00", "-192.52" },
			{ "ANF", "planar_pitching", "4.50", "-173.53" },
			{ "ANF", "lunar_coning", "0.50", "-392.14" },
			{ "ANF", "lunar_coning", "0.77", "-449.81" },
			{ "ANF", "lunar_coning", "0.93", "-463.48" },
			{ "ANF", "lunar_coning", "1.08", "-319.49" },
			{ "ANF", "lunar_coning", "1.11", "-339.80" },
			{ "ANF", "lunar_coning", "1.29", "-447.12" },
			{ "ANF", "lunar_coning", "1.50", "-445.80" },
			{ "ANF", "lunar_coning", "2.00", "-344.75" },
			{ "ANF", "lunar_coning", "2.50", "-339.60" },
			{ "ANF", "lunar_coning", "3.00", "-323.06" },
			{ "ANF", "lunar_coning", "3.50", "-216.74" },
			{ "ANF", "lunar_coning", "4.00", "-179.19" },
			{ "ANF", "lunar_coning", "4.50", "-143.24" },
			{ "AFF", "planar_pitching", "0.60", "-297.42" },
			{ "AFF", "planar_pitching", "0.70", "-307.85" },
			{ "AFF", "planar_pitching", "0.80", "-323.72" },
			{ "AFF", "planar_pitching", "0.90", "-355.21" },
			{ "AFF", "planar_pitching", "0.95", "-337.55" },
			{ "AFF", "planar_pitching", "1.00", "-338.09" },
			{ "AFF", "planar_pitching", "1.05", "-339.05" },
			{ "AFF", "planar_pitching", "1.10", "-331.43" },
			{ "AFF", "planar_pitching", "1.30", "-339.94" },
			{ "AFF", "planar_pitching", "1.50", "-342.18" },
			{ "AFF", "planar_pitching", "1.75", "-333.02" },
			{ "AFF", "planar_pitching", "2.00", "-319.02" },
			{ "AFF", "planar_pitching", "2.50", "-288.64" },
			{ "AFF", "lunar_coning", "0.60", "-280.74" },
			{ "AFF", "lunar_coning", "0.70", "-301.66" },
			{ "AFF", "lunar_coning", "0.80", "-320.50" },
			{ "AFF", "lunar_coning", "0.90", "-397.20" },
			{ "AFF", "lunar_coning", "0.95", "-297.70" },
			{ "AFF", "lunar_coning", "1.00", "-244.68" },
			{ "AFF", "lunar_coning", "1.05", "-271.70" },
			{ "AFF", "lunar_coning", "1.10", "-281.05" },
			{ "AFF", "lunar_coning", "1.30", "-274.58" },
			{ "AFF", "lunar_coning", "1.50", "-270.38" },
			{ "AFF", "lunar_coning", "1.75", "-284.81" },
			{ "AFF", "lunar_coning", "2.00", "-283.53" },
			{ "AFF", "lunar_coning", "2.50", "-280.74" },
	};

	/** StaticMarginReferenceData.ARCAS_SUPERSONIC: TN D-4014 {Mach, CNa per deg, xCP % body length}. */
	static final double[][] ARCAS_SUPERSONIC = {
			{ 1.50, 0.243, 78.2 }, { 1.80, 0.216, 76.3 }, { 2.30, 0.184, 72.1 },
			{ 2.96, 0.165, 67.2 }, { 3.96, 0.145, 61.2 }, { 4.63, 0.140, 56.6 },
	};

	/** ArcasTnD4014AxialForceTest.FIG_5B: {Mach, C_A at alpha 0, stagnation temperature K}. */
	static final double[][] ARCAS_FIG_5B = {
			{ 1.50, 0.536, 339 }, { 1.80, 0.471, 339 }, { 2.30, 0.382, 339 },
			{ 2.96, 0.305, 339 }, { 3.96, 0.235, 352 }, { 4.63, 0.202, 352 },
	};

	/** NacaRm10FinnedBodyDragBenchmarkTest.FULL_SCALE: {Mach, CDT, CDB on frontal area}. */
	static final double[][] RM10_FULL_SCALE = {
			{ 0.95, 0.180, 0.0220 }, { 1.00, 0.250, 0.0496 }, { 1.04, 0.260, 0.0451 }, { 1.10, 0.255, 0.0367 },
			{ 1.20, 0.245, 0.0294 }, { 1.30, 0.240, 0.0294 }, { 1.40, 0.235, 0.0294 }, { 1.50, 0.230, 0.0294 },
			{ 1.60, 0.227, 0.0294 }, { 1.80, 0.220, 0.0312 }, { 2.00, 0.215, 0.0330 }, { 2.20, 0.213, 0.0330 },
			{ 2.50, 0.210, 0.0330 }, { 2.70, 0.205, 0.0330 }, { 2.90, 0.195, 0.0330 }, { 3.00, 0.190, 0.0330 },
	};

	/** NacaRm10FinnedBodyDragBenchmarkTest: TN 3320 Fig. 4 Reynolds number on body length. */
	static final double[][] RM10_RE_MODELS_1_3 = {
			{ 0.8, 33e6 }, { 1.0, 46e6 }, { 1.2, 60e6 }, { 1.4, 76e6 }, { 1.6, 93e6 }, { 1.8, 112e6 },
			{ 2.0, 133e6 }, { 2.2, 155e6 }, { 2.4, 180e6 }, { 2.6, 205e6 } };
	static final double[][] RM10_RE_MODEL_4 = { { 2.6, 92e6 }, { 2.8, 115e6 }, { 3.0, 138e6 }, { 3.3, 170e6 } };

	/**
	 * NacaReport1160Rm10ComponentDragTest: {M, body alone CDT, CDB, CDp, CDf (Fig. 6); with fins
	 * CDT, CDB (Fig. 8)}.
	 */
	static final double[][] REPORT_1160 = {
			{ 1.49, 0.155, 0.034, 0.045, 0.078, 0.255, 0.041 },
			{ 1.59, 0.153, 0.034, 0.045, 0.077, 0.254, 0.039 },
			{ 1.78, 0.150, 0.034, 0.043, 0.075, 0.253, 0.037 },
			{ 1.98, 0.148, 0.034, 0.042, 0.073, 0.251, 0.036 },
	};

	/** HypersonicConeDragBenchmarkTest (dtic_ad0487365_cone_drag_alpha0.csv): {theta, M, Re_L, CD}. */
	static final double[][] AD0487365 = {
			{ 8, 6.5, 1110000, 0.072 }, { 8, 6.5, 1810000, 0.085 }, { 8, 9.0, 2150000, 0.080 },
			{ 8, 14.3, 628000, 0.090 }, { 12, 6.5, 1170000, 0.125 }, { 12, 9.0, 1440000, 0.128 },
			{ 12, 17.2, 215000, 0.150 }, { 16, 6.5, 583000, 0.205 }, { 16, 9.0, 440000, 0.198 },
			{ 16, 14.3, 215000, 0.222 }, { 16, 17.2, 143000, 0.227 },
	};

	/** NacaTn3650TransonicFinDragTest: 6 % wing drag on 200 sq in, {Mach, data}. */
	static final double[][] TN3650_6PCT = { { 0.90, 0.0075 }, { 0.95, 0.0095 }, { 0.975, 0.013 }, { 1.00, 0.019 },
			{ 1.05, 0.020 }, { 1.20, 0.0195 }, { 1.40, 0.0195 }, { 1.60, 0.021 } };

	/** AgardBDragBenchmarkTest: AEDC-TR-70-100 {Mach, CD on wing area}. */
	static final double[][] AGARD_B = { { 0.20, 0.0256 }, { 0.50, 0.0260 }, { 0.80, 0.0280 }, { 0.90, 0.0282 },
			{ 0.95, 0.0297 }, { 1.00, 0.0390 } };

	/** NacaRmA52H28BenchmarkTest.testAggregateMAE: {shapeId, Mach, C_DF}. */
	static final double[][] A52H28 = {
			{ 0, 1.24, 0.085789 }, { 0, 1.44, 0.098947 }, { 0, 1.99, 0.086842 }, { 0, 3.06, 0.082105 }, { 0, 3.67, 0.082632 },
			{ 1, 1.24, 0.116316 }, { 1, 1.44, 0.118947 }, { 1, 1.99, 0.112105 }, { 1, 2.86, 0.099474 }, { 1, 3.06, 0.098947 },
			{ 1, 3.67, 0.095263 },
			{ 2, 1.24, 0.127970 }, { 2, 1.44, 0.114931 }, { 2, 1.99, 0.092718 }, { 2, 3.06, 0.082094 },
			{ 3, 1.24, 0.072436 }, { 3, 1.44, 0.088855 }, { 3, 1.99, 0.092235 }, { 3, 3.06, 0.083543 }, { 3, 3.67, 0.083060 },
			{ 4, 1.24, 0.137628 }, { 4, 1.44, 0.164671 }, { 4, 1.99, 0.203786 }, { 4, 3.06, 0.234692 }, { 4, 3.67, 0.236624 },
	};

	/** BaseDragModelTest / ChapmanLaminarBaseDragTest: TN 3393 {Mach, Re_L, Cpb turbulent, Cpb laminar}. */
	static final double[][] TN3393 = {
			{ 2.73, 4.0e6, 0.1188, 0.1150 }, { 3.49, 5.0e6, 0.0798, 0.0680 },
			{ 4.03, 6.0e6, 0.0660, 0.0493 }, { 4.48, 6.0e6, 0.0584, 0.0391 },
	};

	/** BaseDragModelTest.testHartL52E06MAPE: Hart configuration A anchor points {Mach, CDB}. */
	static final double[][] HART_ANCHOR = { { 0.95, 0.215 }, { 1.00, 0.255 }, { 1.05, 0.265 }, { 1.08, 0.267 },
			{ 1.10, 0.265 }, { 1.15, 0.260 }, { 1.20, 0.255 }, { 1.25, 0.250 }, { 1.30, 0.250 } };

	/** BaseDragForebodyViscousTest.HART_FIG8: {Mach, CDB config A, CDB config C (NaN none)}. */
	static final double[][] HART_FIG8 = {
			{ 0.70, 0.158, 0.121 }, { 0.80, 0.158, 0.121 }, { 0.85, 0.158, 0.121 }, { 0.90, 0.160, 0.125 },
			{ 0.95, 0.172, 0.140 }, { 1.00, 0.222, 0.180 }, { 1.05, 0.247, 0.218 }, { 1.10, 0.236, 0.212 },
			{ 1.15, 0.229, Double.NaN }, { 1.20, 0.228, Double.NaN }, { 1.25, 0.228, Double.NaN },
	};

	/** BaseDragForebodyViscousTest.HART_TOTAL: {Mach, CD config A, CD config E (C's fins + tail nut)}. */
	static final double[][] HART_TOTAL = {
			{ 0.70, 0.228, 0.335 }, { 0.80, 0.228, 0.335 }, { 0.90, 0.232, 0.340 }, { 0.95, 0.250, 0.370 },
			{ 1.05, 0.385, 0.505 }, { 1.10, 0.385, 0.500 }, { 1.20, 0.378, 0.465 }, { 1.30, 0.370, 0.440 },
	};

	/** NasaTmX653K1FloorTest: fin CNa increment per rad {Mach, observed}. */
	static final double[][] TMX653_FIN_INCREMENT = { { 4.06, 1.47 }, { 5.82, 1.15 } };

	/** SupersonicBodyLiftValidationTest.DATCOM_CONE_CYLINDERS: {M, f_N, f_A, CNa}. */
	static final double[][] DATCOM_CONE_CYLINDERS = {
			{ 1.36, 2.84, 0, 1.79 }, { 1.36, 2.84, 0.24, 1.95 }, { 1.36, 2.84, 0.5, 2.17 },
			{ 1.36, 2.84, 0.75, 2.34 }, { 1.36, 2.84, 1.66, 2.58 }, { 1.36, 2.84, 2.0, 2.60 },
			{ 1.36, 2.84, 3.0, 2.58 }, { 1.36, 2.84, 4.0, 2.45 },
			{ 1.72, 2.84, 0, 1.78 }, { 1.72, 2.84, 0.5, 2.22 }, { 1.72, 2.84, 0.75, 2.38 },
			{ 1.72, 2.84, 1.66, 2.61 }, { 1.72, 2.84, 3.0, 2.60 }, { 1.72, 2.84, 5.0, 2.58 },
			{ 3.02, 2.84, 0, 1.83 }, { 3.02, 2.84, 1.66, 2.75 }, { 3.02, 2.84, 5, 3.27 },
			{ 3.02, 2.84, 7, 3.27 }, { 3.02, 2.84, 9, 3.20 },
			{ 3.55, 2.84, 0, 1.91 }, { 3.55, 2.84, 0.24, 1.99 }, { 3.55, 2.84, 1.66, 2.76 },
			{ 3.55, 2.84, 4, 3.19 }, { 3.55, 2.84, 5, 3.28 }, { 3.55, 2.84, 7, 3.43 }, { 3.55, 2.84, 9, 3.50 },
			{ 4.00, 2.84, 0, 1.83 }, { 4.00, 2.84, 0.75, 2.23 }, { 4.00, 2.84, 2, 2.69 },
			{ 4.00, 2.84, 3, 2.98 }, { 4.00, 2.84, 7, 3.32 },
			{ 3.01, 3, 2, 2.82 }, { 3.01, 3, 4, 2.89 }, { 3.01, 3, 7, 3.10 },
			{ 3.01, 5, 0, 1.89 }, { 3.01, 5, 2, 2.42 }, { 3.01, 5, 5, 2.48 },
			{ 3.01, 7, 0, 1.89 }, { 3.01, 7, 3, 2.65 },
			{ 3.49, 3, 7, 3.32 }, { 3.49, 5, 5, 2.93 }, { 3.49, 7, 3, 2.73 },
			{ 4.24, 3, 4, 2.80 }, { 4.24, 3, 7, 3.27 }, { 4.24, 5, 2, 2.40 }, { 4.24, 5, 6, 2.58 },
			{ 4.24, 7, 0, 1.95 }, { 4.24, 7, 3, 2.29 },
			{ 5.04, 3, 2, 2.70 }, { 5.04, 3, 4, 2.66 }, { 5.04, 3, 7, 3.28 },
			{ 5.04, 5, 0, 2.09 }, { 5.04, 5, 2, 2.70 }, { 5.04, 5, 5, 2.93 },
			{ 5.04, 7, 0, 1.94 }, { 5.04, 7, 3, 2.26 },
			{ 4.00, 4, 10, 3.37 },
	};

	/** SupersonicBodyLiftValidationTest.LANDRUM_CONE_CYLINDER: {M, CN(-4), CN(-2), CN(2), CN(4)}. */
	static final double[][] LANDRUM_CONE_CYLINDER = {
			{ 1.60, -0.1723, -0.0844, 0.0799, 0.1731 },
			{ 2.30, -0.2092, -0.1018, 0.0954, 0.2025 },
			{ 2.96, -0.2219, -0.1088, 0.0968, 0.2229 },
			{ 4.63, -0.2358, -0.1142, 0.1077, 0.2253 },
	};

	/** BunescuANFCfdComparatorTest: {Mach, AoA deg, 0 = C_X / 1 = C_N, CFD value}. */
	static final double[][] BUNESCU = {
			{ 0.40, 0.0, 0, 0.46 }, { 0.95, 0.0, 0, 0.91 }, { 1.60, 0.0, 0, 0.78 },
			{ 2.50, 0.0, 0, 0.55 }, { 3.50, 0.0, 0, 0.39 }, { 1.60, 10.0, 1, 3.40 },
	};

	/**
	 * AckeretFinWaveDragBenchmarkTest.testAckeretFormulaHexRectangular: {Mach, thickness mm,
	 * root chord mm, expected tau, tip chord mm, fin height mm}.
	 */
	static final double[][] ACKERET = {
			{ 1.5, 2.0, 40.0, 0.050, 40.0, 50.0 }, { 2.0, 2.0, 40.0, 0.050, 40.0, 50.0 },
			{ 3.0, 2.0, 40.0, 0.050, 40.0, 50.0 }, { 5.0, 2.0, 40.0, 0.050, 40.0, 50.0 },
			{ 2.0, 1.0, 40.0, 0.025, 40.0, 50.0 }, { 2.0, 4.0, 40.0, 0.100, 40.0, 50.0 },
	};
}
