package info.openrocket.core.compare;

import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.function.Predicate;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.aerodynamics.barrowman.FinSetCalc;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.models.atmosphere.AtmosphericConditions;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.SymmetricComponent;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.util.Coordinate;

/**
 * OpenRocket Plus's aerodynamic reference benchmarks (wind-tunnel, range, flight and published
 * CFD / theory) run on whichever program this harness is installed in, with the inputs and the
 * scoring of the OpenRocket Plus tests named per benchmark. Writes
 * {@code aero_benchmarks_long.csv} (one row per point) and {@code aero_benchmarks_summary.csv}
 * (the tests' own metrics) to {@link CompareEnv#outDir()}. Nothing is asserted beyond "ran".
 * <p>
 * Where an OpenRocket Plus test states a fin section that stock OpenRocket lacks,
 * {@link AeroCompat#finOptions} runs every stock section ({@code option} column).
 */
public class AeroBenchmarksTest {

	private static final List<String[]> LONG = Collections.synchronizedList(new ArrayList<>());
	private static final List<String[]> SUMMARY = Collections.synchronizedList(new ArrayList<>());
	private static final String PROGRAM = Compat.VARIANT;

	@BeforeAll
	static void setup() {
		Compat.installInjector(false, List.of());
	}

	@AfterAll
	static void write() throws Exception {
		try (PrintWriter w = CompareEnv.writer("aero_benchmarks_long.csv")) {
			w.println("benchmark,source,quantity,case,mach,alpha_deg,condition,reference_value,program,option,value,err_pct,err_kind,in_metric,notes");
			synchronized (LONG) {
				for (String[] r : LONG) {
					w.println(join(r));
				}
			}
		}
		try (PrintWriter w = CompareEnv.writer("aero_benchmarks_summary.csv")) {
			w.println("benchmark,quantity,metric,n,mach_min,mach_max,program,option,value,notes");
			synchronized (SUMMARY) {
				for (String[] r : SUMMARY) {
					w.println(join(r));
				}
			}
		}
	}

	private static String join(String[] r) {
		StringBuilder s = new StringBuilder();
		for (int i = 0; i < r.length; i++) {
			if (i > 0) {
				s.append(',');
			}
			s.append(CompareEnv.csv(r[i]));
		}
		return s.toString();
	}

	// ------------------------------------------------------------------
	// Recording
	// ------------------------------------------------------------------

	/** One compared point; err is relative percent ("rel") or absolute model - reference ("abs"). */
	private static final class Pt {
		final String benchmark, source, quantity, label, cond, option, errKind, notes;
		final double mach, alpha, ref, value;
		final boolean inMetric;

		Pt(String benchmark, String source, String quantity, String label, double mach, double alpha, String cond,
				double ref, String option, double value, String errKind, boolean inMetric, String notes) {
			this.benchmark = benchmark;
			this.source = source;
			this.quantity = quantity;
			this.label = label;
			this.mach = mach;
			this.alpha = alpha;
			this.cond = cond;
			this.ref = ref;
			this.option = option;
			this.value = value;
			this.errKind = errKind;
			this.inMetric = inMetric;
			this.notes = notes;
		}

		double err() {
			if ("abs".equals(errKind)) {
				return value - ref;
			}
			if ("ratio".equals(errKind)) {
				return 100 * (value / ref - 1);
			}
			return 100 * (value - ref) / ref;
		}
	}

	private static Pt rec(List<Pt> list, String benchmark, String source, String quantity, String label, double mach,
			double alpha, String cond, double ref, String option, double value, String errKind, boolean inMetric,
			String notes) {
		Pt p = new Pt(benchmark, source, quantity, label, mach, alpha, cond, ref, option, value, errKind, inMetric, notes);
		list.add(p);
		LONG.add(new String[] { benchmark, source, quantity, label, f(mach), f(alpha), cond, f(ref), PROGRAM, option,
				f(value), Double.isNaN(ref) ? "" : f(p.err()), errKind, Boolean.toString(inMetric), notes });
		System.out.println(CompareEnv.fmt("[aero] %-14s %-22s %-18s M %6.3f a %5.2f ref %10.5f %-9s %10.5f err %+8.2f%s",
				benchmark, quantity, label, mach, alpha, ref, option, value, p.err(), inMetric ? "" : " (not in metric)"));
		return p;
	}

	private static String f(double v) {
		return Double.isNaN(v) ? "NaN" : CompareEnv.fmt("%.6g", v);
	}

	/** Mean |err| over the points matching quantity/option (and the filter) that are in the metric. */
	private static void summarize(List<Pt> list, String benchmark, String quantity, String metric, String option,
			Predicate<Pt> filter, String notes) {
		double sum = 0;
		double max = 0;
		int n = 0;
		double mMin = Double.POSITIVE_INFINITY;
		double mMax = Double.NEGATIVE_INFINITY;
		boolean nan = false;
		for (Pt p : list) {
			if (!p.quantity.equals(quantity) || !p.option.equals(option) || !p.inMetric || !filter.test(p)) {
				continue;
			}
			double e = p.err();
			if (Double.isNaN(e)) {
				nan = true;
			}
			sum += Math.abs(e);
			max = Math.max(max, Math.abs(e));
			n++;
			mMin = Math.min(mMin, p.mach);
			mMax = Math.max(mMax, p.mach);
		}
		if (n == 0) {
			return;
		}
		double value = nan ? Double.NaN : sum / n;
		SUMMARY.add(new String[] { benchmark, quantity, metric, Integer.toString(n), f(mMin), f(mMax), PROGRAM, option,
				f(value), notes + (nan ? " not available in stock" : CompareEnv.fmt(" (max |err| %.3g)", max)) });
		System.out.println(CompareEnv.fmt("[aero-summary] %-14s %-22s %-28s n=%2d M %.2f-%.2f %-9s %s", benchmark, quantity,
				metric, n, mMin, mMax, option, f(value)));
	}

	private static void summarize(List<Pt> list, String benchmark, String quantity, String metric, String option,
			String notes) {
		summarize(list, benchmark, quantity, metric, option, p -> true, notes);
	}

	private static AerodynamicForces forces(FlightConfiguration config, FlightConditions fc) {
		return new BarrowmanCalculator().getAerodynamicForces(config, fc, new WarningSet());
	}

	// ------------------------------------------------------------------
	// Basic Finner CD, ADA636861 (BasicFinnerDragBenchmarkTest)
	// ------------------------------------------------------------------

	@Test
	void basicFinnerDrag() {
		List<Pt> pts = new ArrayList<>();
		String b = "BF_CD";
		for (String opt : AeroCompat.finOptions(CompareRockets.basicFinnerSection())) {
			for (double[] row : AeroReferenceData.BASIC_FINNER_CX0) {
				Rocket rocket = CompareRockets.basicFinner(opt);
				FlightConfiguration config = rocket.getSelectedConfiguration();
				FlightConditions fc = new FlightConditions(config);
				fc.setMach(row[0]);
				fc.setAOA(0.0);
				AerodynamicForces af = forces(config, fc);
				rec(pts, b, "ADA636861 multiple-fit CX0", "CD", "alpha0", row[0], 0, "default atmosphere", row[1], opt,
						af.getCD(), "rel", true, CompareEnv.fmt("fric %.4f press %.4f base %.4f", af.getFrictionCD(),
								af.getPressureCD(), af.getBaseCD()));
			}
			summarize(pts, b, "CD", "MAPE %", opt, "BasicFinnerDragBenchmarkTest.testDiagnosticAndMAPE");
		}
	}

	// ------------------------------------------------------------------
	// Basic Finner CNa, ADA636861 (StaticMarginValidationTest)
	// ------------------------------------------------------------------

	/** StaticMarginReferenceData.evaluate: {CN/alpha per rad (CP weight at alpha 0), xCP}. */
	private static double[] evaluate(Rocket rocket, double mach, double alphaDeg) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		FlightConditions conditions = new FlightConditions(config);
		conditions.setAtmosphericConditions(new AtmosphericConditions(288.15, 101325.0));
		conditions.setMach(mach);
		conditions.setAOA(Math.toRadians(alphaDeg));
		AerodynamicForces af = forces(config, conditions);
		double alpha = Math.toRadians(alphaDeg);
		double cnPerRad = alpha > 0 ? af.getCN() / alpha : AeroCompat.cpWeight(af);
		return new double[] { cnPerRad, AeroCompat.cpX(af) };
	}

	@Test
	void basicFinnerNormalForce() {
		List<Pt> pts = new ArrayList<>();
		String b = "BF_CNA";
		for (String opt : AeroCompat.finOptions(CompareRockets.basicFinnerSection())) {
			Rocket rocket = CompareRockets.basicFinner(opt);
			for (int i = 0; i < AeroReferenceData.BASIC_FINNER_RANGE_CNA.length; i++) {
				double[] r = AeroReferenceData.BASIC_FINNER_RANGE_CNA[i];
				rec(pts, b, "ADA636861 Table IX", "CNa_zero_alpha", "group" + (i + 1), r[0], 0, "288.15 K 101325 Pa", r[1],
						opt, evaluate(rocket, r[0], 0.0)[0], "rel", true, "");
				double yaw = Math.sqrt(AeroReferenceData.BASIC_FINNER_RANGE_DBSQ[i]);
				rec(pts, b, "ADA636861 Table IX", "CNa_at_range_yaw", "group" + (i + 1), r[0], yaw, "288.15 K 101325 Pa",
						r[1], opt, evaluate(rocket, r[0], yaw)[0], "rel", true, "secant CN/alpha at sqrt(DBSQ)");
			}
			for (double[] r : AeroReferenceData.BASIC_FINNER_TRANSONIC_SHOTS) {
				rec(pts, b, "ADA636861 single shots", "CNa_transonic_shot", "shot", r[0], 0, "288.15 K 101325 Pa", r[1],
						opt, evaluate(rocket, r[0], 0.0)[0], "rel", true, "");
			}
			summarize(pts, b, "CNa_zero_alpha", "MAPE %", opt, "StaticMarginValidationTest.basicFinnerNormalForceSlopeMatchesRangeData");
			summarize(pts, b, "CNa_at_range_yaw", "MAPE %", opt,
					"StaticMarginValidationTest.basicFinnerNormalForceAtTheRangeYawLevelMatchesRangeData");
			summarize(pts, b, "CNa_transonic_shot", "MAPE %", opt, "StaticMarginValidationTest.basicFinnerTransonicNormalForceSlopeResidual (gate is per shot 15%)");
		}
	}

	// ------------------------------------------------------------------
	// Basic Finner / AFF pitch damping (BasicFinnerPitchDampingReferencesTest, BhagwandinSahuCmqComparatorTest)
	// ------------------------------------------------------------------

	private static double damping(Rocket rocket, double mach, double yawDeg, double cg) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(mach);
		conditions.setAOA(Math.toRadians(yawDeg));
		conditions.setPitchCenter(new Coordinate(cg, 0, 0, 0));
		conditions.setPitchRate(0.05);
		return AeroCompat.pitchDampingSum(forces(config, conditions));
	}

	@Test
	void pitchDamping() {
		List<Pt> pts = new ArrayList<>();
		String b = "BF_CMQ";
		double cg = 5.50 * CompareRockets.BF_D;
		List<String> opts = AeroCompat.finOptions(CompareRockets.basicFinnerSection());
		// Stock has no Cmq: one option is enough to record "not available"
		boolean available = !Double.isNaN(damping(CompareRockets.basicFinner(opts.get(0)), 2.0, 0, cg));
		if (!available) {
			opts = List.of(opts.get(0));
		}
		String note = available ? "" : "not available in stock";
		for (String opt : opts) {
			for (String[] r : AeroReferenceData.BASIC_FINNER_CMQ) {
				double mach = Double.parseDouble(r[1]);
				double yaw = Math.sqrt(Double.parseDouble(r[4]));
				boolean ok = "ok".equals(r[5]);
				String q = "IX".equals(r[3]) ? "Cmq_range_groupIX" : "Cmq_range_shot";
				double v = damping(CompareRockets.basicFinner(opt), mach, yaw, cg);
				rec(pts, b, "ADA636861 Table " + r[3], q, r[0], mach, yaw, "CG 5.50 cal", Double.parseDouble(r[2]), opt, v,
						"rel", ok, note + (ok ? "" : " quality " + r[5]));
				if ("IX".equals(r[3])) {
					// The per-shot MAPE of BasicFinnerCmqBenchmarkTest includes the Table IX groups
					rec(pts, b, "ADA636861 Table " + r[3], "Cmq_range_shot", r[0], mach, yaw, "CG 5.50 cal",
							Double.parseDouble(r[2]), opt, v, "rel", ok, note);
				}
			}
			for (String[] r : AeroReferenceData.ARL_TR_6725) {
				if (!"ANF".equals(r[0]) || !"planar_pitching".equals(r[1])) {
					continue;
				}
				double mach = Double.parseDouble(r[2]);
				rec(pts, b, "ARL-TR-6725 Table A-1 planar", "Cmq_planar_CFD", "ANF", mach, 0, "CG 5.50 cal",
						Double.parseDouble(r[3]), opt, damping(CompareRockets.basicFinner(opt), mach, 0, cg), "rel", true, note);
			}
			summarize(pts, b, "Cmq_range_shot", "MAPE % (quality ok)", opt, "BasicFinnerCmqBenchmarkTest / range per shot");
			summarize(pts, b, "Cmq_range_groupIX", "MAPE %", opt, "BasicFinnerPitchDampingReferencesTest range groups");
			summarize(pts, b, "Cmq_planar_CFD", "MAPE %", opt, "BasicFinnerPitchDampingReferencesTest planar all Mach");
			summarize(pts, b, "Cmq_planar_CFD", "MAPE % M>=1.1", opt, p -> p.mach >= 1.1,
					"BasicFinnerPitchDampingReferencesTest planar M>=1.1");
		}

		List<Pt> aff = new ArrayList<>();
		String ba = "AFF_CMQ";
		double cgAff = 4.8 * CompareRockets.BF_D;
		List<String> affOpts = available ? AeroCompat.finOptions(CompareRockets.affSection())
				: List.of(AeroCompat.finOptions(CompareRockets.affSection()).get(0));
		for (String opt : affOpts) {
			Rocket rocket = CompareRockets.airForceModifiedFinner(opt);
			for (String[] r : AeroReferenceData.ARL_TR_6725) {
				if (!"AFF".equals(r[0]) || !"planar_pitching".equals(r[1])) {
					continue;
				}
				double mach = Double.parseDouble(r[2]);
				rec(aff, ba, "ARL-TR-6725 Table A-2 planar", "Cmq_planar_CFD", "AFF", mach, 0, "CG 4.8 cal",
						Double.parseDouble(r[3]), opt, damping(rocket, mach, 0, cgAff), "rel", true, note);
			}
			summarize(aff, ba, "Cmq_planar_CFD", "MAPE %", opt, "BhagwandinSahuCmqComparatorTest AFF");
			summarize(aff, ba, "Cmq_planar_CFD", "MAPE % M>=1.1", opt, p -> p.mach >= 1.1, "BhagwandinSahuCmqComparatorTest AFF");
		}
	}

	// ------------------------------------------------------------------
	// Arcas, NASA TN D-4014 (StaticMarginValidationTest, ArcasTnD4014AxialForceTest)
	// ------------------------------------------------------------------

	@Test
	void arcasStaticStability() {
		List<Pt> pts = new ArrayList<>();
		String b = "ARCAS_STAB";
		for (String opt : AeroCompat.finOptions(CompareRockets.arcasStaticSection())) {
			Rocket rocket = CompareRockets.arcasWindTunnelModel(opt);
			for (double[] r : AeroReferenceData.ARCAS_SUPERSONIC) {
				boolean in = r[0] >= 1.8;
				double cnaPerDeg = evaluate(rocket, r[0], 4.0)[0] * Math.PI / 180;
				rec(pts, b, "NASA TN D-4014 Fig. 5(b)", "CNa_per_deg", "config1", r[0], 4.0, "288.15 K 101325 Pa", r[1], opt,
						cnaPerDeg, "rel", in, "secant 0-4 deg");
				double xcp = 100 * evaluate(rocket, r[0], 1.0)[1] / CompareRockets.ARCAS_LENGTH;
				rec(pts, b, "NASA TN D-4014 Fig. 7", "xCP_pct_length", "config1", r[0], 1.0, "288.15 K 101325 Pa", r[2], opt,
						xcp, "abs", in, "error in % of body length");
			}
			summarize(pts, b, "CNa_per_deg", "MAPE % (M>=1.8)", opt, "StaticMarginValidationTest.arcasNormalForceSlopeMatchesTnD4014");
			summarize(pts, b, "xCP_pct_length", "MAE %L (M>=1.8)", opt, "StaticMarginValidationTest.arcasCenterOfPressureMatchesTnD4014");
		}
	}

	@Test
	void arcasAxialForce() {
		List<Pt> pts = new ArrayList<>();
		String b = "ARCAS_CA";
		for (String opt : AeroCompat.finOptions(CompareRockets.arcasAxialSection())) {
			StringBuilder notes = new StringBuilder();
			Rocket rocket = CompareRockets.arcasAxialModel(opt, notes);
			FlightConfiguration config = rocket.getSelectedConfiguration();
			for (double[] point : AeroReferenceData.ARCAS_FIG_5B) {
				double mach = point[0];
				double t = point[2] / (1 + 0.2 * mach * mach);
				AtmosphericConditions probe = new AtmosphericConditions(t, 101325);
				double velocity = mach * probe.getMachSpeed();
				double nu = velocity / 9.84e6;
				FlightConditions fc = new FlightConditions(config);
				fc.setAtmosphericConditions(new AtmosphericConditions(t, 101325 * probe.getKinematicViscosity() / nu));
				fc.setMach(mach);
				fc.setAOA(0);
				String turb = AeroCompat.forceTurbulent(fc);
				double cd = forces(config, fc).getCD();
				rec(pts, b, "NASA TN D-4014 Fig. 5(b)", "CA_alpha0", "config1", mach, 0, "Re 9.84e6/m T0 " + point[2], point[1],
						opt, cd, "ratio", true, notes + "; " + turb);
			}
			summarize(pts, b, "CA_alpha0", "mean |CD/CA-1| %", opt, "ArcasTnD4014AxialForceTest.zeroLiftAxialForceFollowsFigure5b");
		}
	}

	// ------------------------------------------------------------------
	// NACA RM-10 (NacaRm10FinnedBodyDragBenchmarkTest, NacaReport1160Rm10ComponentDragTest)
	// ------------------------------------------------------------------

	private static double rm10Reynolds(double mach) {
		double[][] t = mach <= 2.6 ? AeroReferenceData.RM10_RE_MODELS_1_3 : AeroReferenceData.RM10_RE_MODEL_4;
		if (mach <= t[0][0]) {
			return t[0][1];
		}
		for (int i = 0; i < t.length - 1; i++) {
			if (mach <= t[i + 1][0]) {
				double w = (mach - t[i][0]) / (t[i + 1][0] - t[i][0]);
				return t[i][1] + w * (t[i + 1][1] - t[i][1]);
			}
		}
		return t[t.length - 1][1];
	}

	@Test
	void rm10FullScale() {
		List<Pt> pts = new ArrayList<>();
		String b = "RM10_TN3320";
		double bodyLength = 146.5 * CompareRockets.INCH;
		for (String opt : AeroCompat.finOptions(CompareRockets.rm10Section(1.0))) {
			for (double[] row : AeroReferenceData.RM10_FULL_SCALE) {
				double mach = row[0];
				Rocket rocket = CompareRockets.rm10FullScale(opt);
				FlightConfiguration config = rocket.getSelectedConfiguration();
				double t = 250.0;
				AtmosphericConditions probe = new AtmosphericConditions(t, 101325);
				double re0 = mach * probe.getMachSpeed() * bodyLength / probe.getKinematicViscosity();
				FlightConditions fc = new FlightConditions(config);
				fc.setAtmosphericConditions(new AtmosphericConditions(t, 101325 * rm10Reynolds(mach) / re0));
				fc.setMach(mach);
				fc.setAOA(0);
				AerodynamicForces af = forces(config, fc);
				String cond = CompareEnv.fmt("Re_L %.3g", rm10Reynolds(mach));
				rec(pts, b, "NACA TN 3320 Fig. 7/9", "CD_fore", "full scale", mach, 0, cond, row[1] - row[2], opt,
						af.getCD() - af.getBaseCD(), "rel", true, "fore = total - base");
				rec(pts, b, "NACA TN 3320 Fig. 7", "CD_total", "full scale", mach, 0, cond, row[1], opt, af.getCD(), "rel",
						true, "");
				rec(pts, b, "NACA TN 3320 Fig. 9", "CD_base", "full scale", mach, 0, cond, row[2], opt, af.getBaseCD(), "rel",
						true, "");
			}
			summarize(pts, b, "CD_fore", "MAPE %", opt, "NacaRm10FinnedBodyDragBenchmarkTest.foreDragMatchesFlight (gated)");
			summarize(pts, b, "CD_total", "MAPE %", opt, "printed, not gated");
			summarize(pts, b, "CD_base", "MAPE %", opt, "printed, not gated");
		}
	}

	private static double[] rm10Components(boolean withFins, double mach, String opt) {
		Rocket rocket = CompareRockets.rm10HalfScale(withFins, opt);
		FlightConfiguration config = rocket.getSelectedConfiguration();
		double t = 300.0 / (1 + 0.2 * mach * mach);
		AtmosphericConditions probe = new AtmosphericConditions(t, 101325);
		double bodyLength = 146.5 * CompareRockets.INCH * 0.5;
		double re0 = mach * probe.getMachSpeed() * bodyLength / probe.getKinematicViscosity();
		FlightConditions fc = new FlightConditions(config);
		fc.setAtmosphericConditions(new AtmosphericConditions(t, 101325 * 30e6 / re0));
		fc.setMach(mach);
		fc.setAOA(0);
		AerodynamicForces f = forces(config, fc);
		return new double[] { f.getCD(), f.getBaseCD(), f.getPressureCD(), f.getFrictionCD() };
	}

	@Test
	void rm10Report1160() {
		List<Pt> pts = new ArrayList<>();
		String b = "RM10_R1160";
		for (String opt : AeroCompat.finOptions(CompareRockets.rm10Section(0.5))) {
			for (double[] r : AeroReferenceData.REPORT_1160) {
				double mach = r[0];
				double[] body = rm10Components(false, mach, opt);
				double[] finned = rm10Components(true, mach, opt);
				double finIncrement = (r[5] - r[6]) - (r[1] - r[2]);
				double orpFinIncrement = (finned[0] - finned[1]) - (body[0] - body[1]);
				String c = "R 30e6, T0 300 K";
				rec(pts, b, "NACA Report 1160 Figs. 6, 8", "fin_foredrag_increment", "half scale", mach, 0, c, finIncrement, opt,
						orpFinIncrement, "rel", true, "(finned fore) - (body fore)");
				rec(pts, b, "NACA Report 1160 Fig. 6", "body_friction", "body alone", mach, 0, c, r[4], opt, body[3], "rel", true, "");
				rec(pts, b, "NACA Report 1160 Fig. 6", "body_base", "body alone", mach, 0, c, r[2], opt, body[1], "rel", true, "");
				rec(pts, b, "NACA Report 1160 Fig. 6", "body_pressure", "body alone", mach, 0, c, r[3], opt, body[2], "rel", true,
						"forebody pressure drag");
				rec(pts, b, "NACA Report 1160 Fig. 6", "body_total", "body alone", mach, 0, c, r[1], opt, body[0], "rel", true, "");
				rec(pts, b, "NACA Report 1160 Fig. 8", "finned_total", "with fins", mach, 0, c, r[5], opt, finned[0], "rel", true, "");
				rec(pts, b, "NACA Report 1160 Fig. 8", "finned_base", "with fins", mach, 0, c, r[6], opt, finned[1], "rel", true, "");
			}
			for (String q : new String[] { "fin_foredrag_increment", "body_friction", "body_base", "body_pressure", "body_total",
					"finned_total", "finned_base" }) {
				summarize(pts, b, q, "MAPE %", opt, "NacaReport1160Rm10ComponentDragTest");
			}
		}
	}

	// ------------------------------------------------------------------
	// Hypersonic cones, DTIC AD0487365 (HypersonicConeDragBenchmarkTest)
	// ------------------------------------------------------------------

	@Test
	void hypersonicCones() {
		List<Pt> pts = new ArrayList<>();
		String b = "HYPER_CONE";
		for (double[] row : AeroReferenceData.AD0487365) {
			Rocket rocket = CompareRockets.hypersonicCone(row[0]);
			FlightConfiguration config = rocket.getSelectedConfiguration();
			FlightConditions fc = new FlightConditions(config);
			fc.setMach(row[1]);
			fc.setAOA(0.0);
			// atmosphereForReL: the standard atmosphere's temperature, the pressure that gives Re_L
			AtmosphericConditions standard = new AtmosphericConditions();
			double velocity = row[1] * standard.getMachSpeed();
			double targetNu = velocity * config.getLengthAerodynamic() / row[2];
			double pressure = standard.getPressure() * standard.getKinematicViscosity() / targetNu;
			fc.setAtmosphericConditions(new AtmosphericConditions(standard.getTemperature(), pressure));
			AerodynamicForces af = forces(config, fc);
			rec(pts, b, "DTIC AD0487365 Table II", "CD", CompareEnv.fmt("cone %.0f deg", row[0]), row[1], 0,
					CompareEnv.fmt("Re_L %.3g", row[2]), row[3], "native", af.getCD(), "rel", true,
					CompareEnv.fmt("press %.4f fric %.4f base %.4f", af.getPressureCD(), af.getFrictionCD(), af.getBaseCD()));
		}
		summarize(pts, b, "CD", "MAPE %", "native", "HypersonicConeDragBenchmarkTest.printDiagnosticTable");
	}

	// ------------------------------------------------------------------
	// NACA TN 3650 delta wings (NacaTn3650TransonicFinDragTest)
	// ------------------------------------------------------------------

	private static double[] tn3650WingDrag(double tc, double mach, String opt) {
		double sref = Math.PI * 2.5 * 2.5;
		double reMac = 3.5e6 + (mach - 0.61) / (1.75 - 0.61) * (14.2e6 - 3.5e6);
		double[] out = new double[2];
		double[] sign = { 1, -1 };
		boolean[] withWings = { true, false };
		for (int k = 0; k < 2; k++) {
			Rocket r = CompareRockets.tn3650Vehicle(tc, withWings[k], opt);
			FlightConditions fc = new FlightConditions(r.getSelectedConfiguration());
			AtmosphericConditions probe = new AtmosphericConditions(260, 101325);
			double re0 = mach * probe.getMachSpeed() * 15.25 * CompareRockets.INCH / probe.getKinematicViscosity();
			fc.setAtmosphericConditions(new AtmosphericConditions(260, 101325 * reMac / re0));
			fc.setMach(mach);
			fc.setAOA(0);
			AerodynamicForces f = forces(r.getSelectedConfiguration(), fc);
			out[0] += sign[k] * f.getCD() * sref / 200.0;
			out[1] += sign[k] * f.getPressureCD() * sref / 200.0;
		}
		return out;
	}

	@Test
	void tn3650DeltaWings() {
		List<Pt> pts = new ArrayList<>();
		String b = "TN3650_WING";
		for (String opt : AeroCompat.finOptions(CompareRockets.tn3650Section(0.06))) {
			for (double[] row : AeroReferenceData.TN3650_6PCT) {
				double[] d = tn3650WingDrag(0.06, row[0], opt);
				rec(pts, b, "NACA TN 3650 Fig. 6(a)", "wing_CD_6pct", "6% double wedge", row[0], 0, "Re_MAC per Fig. 3", row[1],
						opt, d[0], "rel", true, CompareEnv.fmt("wing pressure CD %.4f", d[1]));
			}
			summarize(pts, b, "wing_CD_6pct", "MAPE %", opt, "NacaTn3650TransonicFinDragTest (printed; gate is the shape)");
			for (double tc : new double[] { 0.06, 0.03 }) {
				double w09 = tn3650WingDrag(tc, 0.90, opt)[1];
				double w10 = tn3650WingDrag(tc, 1.00, opt)[1];
				double w12 = tn3650WingDrag(tc, 1.20, opt)[1];
				rec(pts, b, "NACA TN 3650 shape", "wave_M1.0_over_M1.2", CompareEnv.fmt("t/c %.2f", tc), 1.0, 0, "", Double.NaN,
						opt, w10 / w12, "rel", false, "ORP gate: >= 0.9");
				rec(pts, b, "NACA TN 3650 shape", "wave_M0.9_over_M1.2", CompareEnv.fmt("t/c %.2f", tc), 0.9, 0, "", Double.NaN,
						opt, w09 / w12, "rel", false, "ORP gate: <= 0.3");
			}
		}
	}

	// ------------------------------------------------------------------
	// AGARD-B, AEDC-TR-70-100 (AgardBDragBenchmarkTest)
	// ------------------------------------------------------------------

	@Test
	void agardB() {
		List<Pt> pts = new ArrayList<>();
		String b = "AGARD_B";
		double areaRatio = Math.PI * 0.025 * 0.025 / 0.01710345;
		for (double[] row : AeroReferenceData.AGARD_B) {
			Rocket rocket = CompareRockets.agardB();
			FlightConfiguration config = rocket.getSelectedConfiguration();
			FlightConditions fc = new FlightConditions(config);
			fc.setMach(row[0]);
			fc.setAOA(0.0);
			rec(pts, b, "AEDC-TR-70-100", "CD_wing_ref", "alpha0", row[0], 0, "default atmosphere", row[1], "native",
					forces(config, fc).getCD() * areaRatio, "rel", true, "");
		}
		summarize(pts, b, "CD_wing_ref", "MAPE %", "native", "AgardBDragBenchmarkTest (per-point gates 50-60%)");
	}

	// ------------------------------------------------------------------
	// NACA RM A52H28 noses (NacaRmA52H28BenchmarkTest)
	// ------------------------------------------------------------------

	@Test
	void a52h28Noses() {
		List<Pt> pts = new ArrayList<>();
		List<Pt> abs = new ArrayList<>();
		String b = "A52H28";
		Rocket[] rockets = new Rocket[5];
		for (int i = 0; i < 5; i++) {
			rockets[i] = CompareRockets.nacaA52Nose(i);
		}
		for (double[] row : AeroReferenceData.A52H28) {
			int shape = (int) row[0];
			FlightConfiguration config = rockets[shape].getSelectedConfiguration();
			FlightConditions fc = new FlightConditions(config);
			fc.setMach(row[1]);
			fc.setAOA(0.0);
			AerodynamicForces af = forces(config, fc);
			double v = af.getPressureCD() + af.getFrictionCD();
			rec(pts, b, "NACA RM A52H28", "CD_fore", CompareRockets.A52_SHAPES[shape], row[1], 0, "default atmosphere", row[2],
					"native", v, "rel", true, "pressure + friction");
			abs.add(new Pt(b, "", "CD_fore_abs", CompareRockets.A52_SHAPES[shape], row[1], 0, "", row[2], "native", v, "abs",
					true, ""));
		}
		summarize(pts, b, "CD_fore", "MAPE %", "native", "NacaRmA52H28BenchmarkTest (per-point)");
		summarize(abs, b, "CD_fore_abs", "MAE (abs CD)", "native", "NacaRmA52H28BenchmarkTest.testAggregateMAE");
	}

	// ------------------------------------------------------------------
	// Base drag: NACA TN 3393, Hart RM L52E06 (BaseDragModelTest, ChapmanLaminarBaseDragTest,
	// BaseDragForebodyViscousTest, PublicationAnalyticalDataExportTest)
	// ------------------------------------------------------------------

	@Test
	void tn3393BaseDrag() {
		List<Pt> pts = new ArrayList<>();
		String b = "TN3393_BASE";
		for (double[] r : AeroReferenceData.TN3393) {
			String c = CompareEnv.fmt("Re_L %.3g", r[1]);
			rec(pts, b, "NACA TN 3393 Figs. 9(b)/10(b)/16", "Cpb_turbulent_function", "base CD function", r[0], 0, c, r[2],
					"native", BarrowmanCalculator.calculateBaseCD(r[0]), "rel", true, "BarrowmanCalculator.calculateBaseCD");
			rec(pts, b, "NACA TN 3393 Figs. 9(b)/16", "Cpb_laminar_function", "laminar base function", r[0], 0, c, r[3],
					"native", AeroCompat.laminarBaseCD(r[0], r[1]), "rel", true, AeroCompat.laminarBaseNote());
		}
		Rocket laminar = CompareRockets.tn3393OgiveCylinder(true);
		Rocket turbulent = CompareRockets.tn3393OgiveCylinder(false);
		for (double[] r : AeroReferenceData.TN3393) {
			for (int k = 0; k < 2; k++) {
				FlightConfiguration config = (k == 0 ? laminar : turbulent).getSelectedConfiguration();
				double length = config.getLengthAerodynamic();
				AtmosphericConditions standard = new AtmosphericConditions(288.15, 101325.0);
				double velocity = r[0] * standard.getMachSpeed();
				double pressure = standard.getPressure() * standard.getKinematicViscosity() * r[1] / (velocity * length);
				AtmosphericConditions atm = new AtmosphericConditions(standard.getTemperature(), Math.max(2_500.0, pressure));
				FlightConditions fc = new FlightConditions(config);
				fc.setMach(r[0]);
				fc.setAOA(0.0);
				fc.setAtmosphericConditions(atm);
				AerodynamicForces af = forces(config, fc);
				rec(pts, b, "NACA TN 3393", k == 0 ? "Cpb_laminar_vehicle" : "Cpb_turbulent_vehicle",
						k == 0 ? "perfect finish" : "normal finish", r[0], 0, CompareEnv.fmt("Re_L %.3g", r[1]),
						k == 0 ? r[3] : r[2], "native", af.getBaseCD(), "rel", true,
						"whole-vehicle base CD of the l/d 5 ogive-cylinder (PublicationAnalyticalDataExportTest geometry)");
			}
		}
		for (String q : new String[] { "Cpb_turbulent_function", "Cpb_laminar_function", "Cpb_turbulent_vehicle",
				"Cpb_laminar_vehicle" }) {
			summarize(pts, b, q, "MAPE %", "native", "BaseDragModelTest / ChapmanLaminarBaseDragTest");
		}
	}

	private static FlightConditions hartConditions(FlightConfiguration config, double m) {
		FlightConditions fc = new FlightConditions(config);
		AtmosphericConditions sea = new AtmosphericConditions(288.15, 101325);
		double velocity = m * sea.getMachSpeed();
		double nuTarget = velocity * CompareRockets.HART_LENGTH / (2.25e7 * m / 0.8);
		fc.setAtmosphericConditions(new AtmosphericConditions(288.15, 101325 * sea.getKinematicViscosity() / nuTarget));
		fc.setMach(m);
		fc.setAOA(0);
		return fc;
	}

	private static double hartBodyBaseCd(Rocket rocket, double m) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		Map<RocketComponent, AerodynamicForces> map = new BarrowmanCalculator().getForceAnalysis(config,
				hartConditions(config, m), new WarningSet());
		double base = 0;
		for (Map.Entry<RocketComponent, AerodynamicForces> e : map.entrySet()) {
			if (e.getKey() instanceof SymmetricComponent) {
				base += e.getValue().getBaseCD();
			}
		}
		return base;
	}

	@Test
	void hartBaseDrag() {
		List<Pt> pts = new ArrayList<>();
		String b = "HART_L52E06";
		Rocket a = CompareRockets.hartBody(false);
		Rocket c = CompareRockets.hartBody(true);
		for (double[] row : AeroReferenceData.HART_FIG8) {
			String cond = "Re_L 2.25e7 x M/0.8";
			rec(pts, b, "NACA RM L52E06 Fig. 8", "CDB_configA", "finless", row[0], 0, cond, row[1], "native",
					hartBodyBaseCd(a, row[0]), "rel", true, "");
			if (!Double.isNaN(row[2])) {
				rec(pts, b, "NACA RM L52E06 Fig. 8", "CDB_configC", "4 swept fins", row[0], 0, cond, row[2], "native",
						hartBodyBaseCd(c, row[0]), "rel", true, "");
			}
		}
		for (double[] row : AeroReferenceData.HART_TOTAL) {
			FlightConfiguration ca = a.getSelectedConfiguration();
			FlightConfiguration cc = c.getSelectedConfiguration();
			rec(pts, b, "NACA RM L52E06 Fig. 9", "CD_total_configA", "finless", row[0], 0, "Re_L 2.25e7 x M/0.8", row[1],
					"native", forces(ca, hartConditions(ca, row[0])).getCD(), "rel", true, "printed, not gated in ORP");
			rec(pts, b, "NACA RM L52E06 Fig. 10", "CD_total_configE", "4 swept fins (+tail nut)", row[0], 0,
					"Re_L 2.25e7 x M/0.8", row[2], "native", forces(cc, hartConditions(cc, row[0])).getCD(), "rel", true,
					"model is configuration C; printed, not gated in ORP");
		}
		for (double[] row : AeroReferenceData.HART_ANCHOR) {
			rec(pts, b, "NACA RM L52E06 (csv anchors)", "CDB_function_anchor", "base CD function", row[0], 0, "", row[1],
					"native", BarrowmanCalculator.calculateBaseCD(row[0]), "rel", true, "BarrowmanCalculator.calculateBaseCD");
		}
		for (String q : new String[] { "CDB_configA", "CDB_configC", "CD_total_configA", "CD_total_configE",
				"CDB_function_anchor" }) {
			summarize(pts, b, q, "MAPE %", "native", "BaseDragForebodyViscousTest / BaseDragModelTest.testHartL52E06MAPE");
		}
	}

	// ------------------------------------------------------------------
	// NASA TM X-653 fin increment (NasaTmX653K1FloorTest)
	// ------------------------------------------------------------------

	private static double vehicleCNa(Rocket rocket, double mach) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(mach);
		conditions.setAOA(0.0);
		conditions.setAtmosphericConditions(new AtmosphericConditions(288.15, 101325.0));
		return AeroCompat.cpWeight(forces(config, conditions));
	}

	@Test
	void tmX653FinIncrement() {
		List<Pt> pts = new ArrayList<>();
		String b = "TMX653";
		for (double[] r : AeroReferenceData.TMX653_FIN_INCREMENT) {
			double inc = vehicleCNa(CompareRockets.tmX653(true), r[0]) - vehicleCNa(CompareRockets.tmX653(false), r[0]);
			rec(pts, b, "NASA TM X-653 Figs. 3(a), 11(a)", "fin_CNa_increment", "N_B C F_S - N_B C", r[0], 0,
					"288.15 K 101325 Pa", r[1], "native", inc, "rel", true, "per rad");
		}
		summarize(pts, b, "fin_CNa_increment", "MAPE %", "native", "NasaTmX653K1FloorTest.testFinIncrementVsTmX653");
	}

	// ------------------------------------------------------------------
	// Finless cone-cylinders (SupersonicBodyLiftValidationTest)
	// ------------------------------------------------------------------

	private static double[] normalForce(Rocket rocket, double mach, double alphaDeg) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		FlightConditions conditions = new FlightConditions(config);
		conditions.setAtmosphericConditions(new AtmosphericConditions(288.15, 101325.0));
		conditions.setMach(mach);
		conditions.setAOA(Math.toRadians(alphaDeg));
		AerodynamicForces af = forces(config, conditions);
		return new double[] { af.getCN(), AeroCompat.cpWeight(af) };
	}

	@Test
	void coneCylinderBodyLift() {
		List<Pt> pts = new ArrayList<>();
		String b = "BODY_CNA";
		for (double[] r : AeroReferenceData.DATCOM_CONE_CYLINDERS) {
			double cna = normalForce(CompareRockets.coneCylinder(r[1], r[2]), r[0], 0)[1];
			rec(pts, b, "DATCOM Table 4.2.1.1-B test data", "CNa_cone_cylinder", CompareEnv.fmt("fN %.2f fA %.2f", r[1], r[2]),
					r[0], 0, "288.15 K 101325 Pa", r[3], "native", cna, "rel", true, "");
		}
		summarize(pts, b, "CNa_cone_cylinder", "MAPE %", "native",
				"SupersonicBodyLiftValidationTest.coneCylinderNormalForceSlopeMatchesDatcomTestData");
		Rocket rocket = CompareRockets.coneCylinder(3.0, 11.0 / 3.0);
		for (double[] r : AeroReferenceData.LANDRUM_CONE_CYLINDER) {
			double cn2 = (r[3] - r[2]) / 2;
			double cn4 = (r[4] - r[1]) / 2;
			double dataGrowth = cn4 / (2 * cn2) - 1;
			double model2 = normalForce(rocket, r[0], 2)[0];
			double model4 = normalForce(rocket, r[0], 4)[0];
			rec(pts, b, "NASA TM-78813 Table I", "Landrum_CN_2deg", "fN 3 fA 3.67", r[0], 2, "288.15 K 101325 Pa", cn2,
					"native", model2, "rel", true, "");
			rec(pts, b, "NASA TM-78813 Table I", "Landrum_CN_4deg", "fN 3 fA 3.67", r[0], 4, "288.15 K 101325 Pa", cn4,
					"native", model4, "rel", true, "");
			rec(pts, b, "NASA TM-78813 Table I", "Landrum_growth_2_to_4", "fN 3 fA 3.67", r[0], 4, "288.15 K 101325 Pa",
					dataGrowth, "native", model4 / (2 * model2) - 1, "abs", true, "CN(4)/(2 CN(2)) - 1; ORP gate |diff| <= 0.03");
		}
		summarize(pts, b, "Landrum_CN_2deg", "MAPE %", "native", "printed");
		summarize(pts, b, "Landrum_CN_4deg", "MAPE %", "native", "ORP gates only M 4.63 within 3%");
		summarize(pts, b, "Landrum_growth_2_to_4", "mean |abs diff|", "native",
				"SupersonicBodyLiftValidationTest.coneCylinderNormalForceGrowthMatchesLandrum");
	}

	// ------------------------------------------------------------------
	// Bunescu et al. 2025 URANS CFD on the Basic Finner (BunescuANFCfdComparatorTest)
	// ------------------------------------------------------------------

	@Test
	void bunescuCfd() {
		List<Pt> pts = new ArrayList<>();
		String b = "BUNESCU_CFD";
		for (String opt : AeroCompat.finOptions(CompareRockets.basicFinnerSection())) {
			for (double[] row : AeroReferenceData.BUNESCU) {
				Rocket rocket = CompareRockets.basicFinner(opt);
				FlightConfiguration config = rocket.getSelectedConfiguration();
				FlightConditions fc = new FlightConditions(config);
				fc.setMach(row[0]);
				fc.setAOA(Math.toRadians(row[1]));
				AerodynamicForces af = forces(config, fc);
				boolean cx = row[2] == 0;
				rec(pts, b, "Bunescu et al. 2025 Fig. 10", cx ? "C_X" : "C_N", cx ? "alpha0" : "alpha10", row[0], row[1],
						"default atmosphere", row[3], opt, cx ? af.getCD() : af.getCN(), "rel", true, "");
			}
			summarize(pts, b, "C_X", "MAPE %", opt, "BunescuANFCfdComparatorTest (C_X points)");
			summarize(pts, b, "C_N", "MAPE %", opt, "BunescuANFCfdComparatorTest (C_N point)");
		}
	}

	// ------------------------------------------------------------------
	// Ackeret linear theory (AckeretFinWaveDragBenchmarkTest) - published theory, not data
	// ------------------------------------------------------------------

	@Test
	void ackeretFinWaveDrag() {
		List<Pt> pts = new ArrayList<>();
		String b = "ACKERET";
		for (double[] row : AeroReferenceData.ACKERET) {
			double mach = row[0];
			double thickness = row[1] / 1000.0;
			double rootChord = row[2] / 1000.0;
			double tipChord = row[4] / 1000.0;
			double finHeight = row[5] / 1000.0;
			FinSection section = FinSection.of("HEXAGONAL", thickness);
			for (String opt : AeroCompat.finOptions(section)) {
				Object[] result = CompareRockets.ackeretFinRocket(thickness, rootChord, tipChord, 0.0, finHeight, 4, section, opt);
				Rocket rocket = (Rocket) result[0];
				TrapezoidFinSet fins = (TrapezoidFinSet) result[1];
				FinSetCalc calc = new FinSetCalc(fins);
				FlightConditions cond = new FlightConditions(rocket.getSelectedConfiguration());
				cond.setMach(mach);
				double tau = thickness / calc.getMACLength();
				double stag = BarrowmanCalculator.calculateStagnationCD(mach);
				double base = BarrowmanCalculator.calculateBaseCD(mach);
				double pressCD = calc.calculatePressureCD(cond, stag, base, new WarningSet());
				double expected = 4.0 * tau * tau / Math.sqrt(mach * mach - 1.0) * fins.getPlanformArea() / cond.getRefArea();
				rec(pts, b, "Ackeret (1925) linear theory", "fin_pressure_CD", CompareEnv.fmt("tau %.3f", tau), mach, 0, "",
						expected, opt, pressCD, "rel", true, "analytic reference, FinSetCalc.calculatePressureCD, body reference area");
			}
		}
		for (String opt : AeroCompat.finOptions(FinSection.of("HEXAGONAL", 0.002))) {
			summarize(pts, b, "fin_pressure_CD", "mean |rel err| %", opt,
					"AckeretFinWaveDragBenchmarkTest.testAckeretFormulaHexRectangular (gate 30% per point)");
		}
	}
}
