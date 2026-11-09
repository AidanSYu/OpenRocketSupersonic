package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.fail;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import java.util.TreeSet;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import com.google.inject.AbstractModule;
import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.util.Modules;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.database.motor.MotorDatabase;
import info.openrocket.core.database.motor.ThrustCurveMotorSetDatabase;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.startup.Application;

/**
 * Subsonic regression gate against upstream OpenRocket.
 * <p>
 * {@code upstream-golden/subsonic_aero.csv} holds upstream {@code unstable} (6916993f8, whose aerodynamics
 * package is identical to this fork's merge base) results for every case in {@link SubsonicParityCases}:
 * ten bundled example rockets plus three programmatic ones, at M = 0.1/0.3/0.5/0.7/0.8 and
 * alpha = 0/2/8 deg, total and per component: CN, CNa, CP x, Cm and CD (friction / pressure / base).
 * {@code upstream-golden/README.md} says how to regenerate it. This test recomputes every row with the
 * fork's {@link BarrowmanCalculator}, keys rows by (rocket, Mach, alpha, component index), and checks:
 * <ol>
 * <li><b>STABILITY</b>: CN, CNa, CPx and Cm at alpha &le; 2 deg and M &le; 0.7 equal upstream to
 * {@value #REL_TOL} relative or {@value #ABS_TOL} absolute. {@link #STABILITY_ALLOWLIST} holds only fixes of
 * upstream defects; otherwise the fork claims subsonic stability is unchanged.</li>
 * <li><b>TERM_SUM</b>: wherever upstream's CD is exactly CDfriction + CDpressure + CDbase (every row), the
 * fork's must be too, so drag that is added to a total without being booked to a term fails.</li>
 * <li><b>REGRESSION</b>: a component's friction / pressure / base term differs from upstream and
 * (component type, term) is not in {@link #DRAG_ALLOWLIST}, or the Mach number is outside the entry's
 * active range.</li>
 * <li><b>DRIFT</b>: an allow-listed component term, or an assembly row (TOTAL, Rocket, stages, pod sets),
 * differs from upstream by something other than the fork-minus-upstream delta pinned in
 * {@code upstream-golden/subsonic_fork_deltas.csv}. Assembly rows only aggregate their children, so
 * they are checked only in cases whose component rows all pass; otherwise they would repeat the
 * component failure.</li>
 * </ol>
 * A failure prints one line per (check, component type|quantity) with the case count, rockets and
 * largest delta, followed by the first individual rows.
 * <p>
 * <b>Maintenance rule.</b> A change that deliberately alters a subsonic drag term must, in the same commit,
 * (a) add or edit a {@link #DRAG_ALLOWLIST} entry whose reason cites the literature, and (b) regenerate
 * the pinned deltas by running this test with the environment variable
 * {@code PARITY_WRITE_DELTAS=<absolute path to core/src/test/resources/upstream-golden/subsonic_fork_deltas.csv>}
 * (Gradle does not forward {@code -D} properties to test JVMs) and review the diff. The pinned file only
 * records allow-listed component terms and assembly drag, so it reads as the table of intentional
 * changes. Never widen {@link #REL_TOL}/{@link #ABS_TOL} to make a case pass.
 */
@Tag("parity")
public class SubsonicUpstreamParityTest {

	static final double REL_TOL = 1e-6;
	static final double ABS_TOL = 1e-9;
	static final double STABILITY_MAX_ALPHA_DEG = 2;
	static final double STABILITY_MAX_MACH = 0.7;

	/** An intentional fork model: why it differs from upstream, and the lowest Mach at which it acts. */
	static final class Allowance {
		final String reason;
		final double minMach;

		Allowance(String reason, double minMach) {
			this.reason = reason;
			this.minMach = minMach;
		}
	}

	/**
	 * Stability changes that are intentional, keyed "compType|quantity". Only upstream defects belong
	 * here; a fork model change is not a reason.
	 */
	static final Map<String, Allowance> STABILITY_ALLOWLIST = new LinkedHashMap<>();
	static {
		String tubeCP = "upstream TubeFinSetCalc never computes its CP interpolation polynomial, so from M 0.5 "
				+ "the tube-fin CP sits at the leading edge (TubeFinSetCalc.cpFraction)";
		STABILITY_ALLOWLIST.put("TubeFinSet|CPx", new Allowance(tubeCP, 0.5));
		STABILITY_ALLOWLIST.put("TubeFinSet|Cm", new Allowance(tubeCP, 0.5));
	}

	/**
	 * Component drag-term changes that are intentional fork models, keyed "compType|term". Each value
	 * must be pinned in subsonic_fork_deltas.csv. Anything not listed here (nose / flare pressure drag,
	 * fin base drag, rail buttons, ...) has to match upstream exactly.
	 */
	static final Map<String, Allowance> DRAG_ALLOWLIST = new LinkedHashMap<>();
	static {
		// BarrowmanDragCalculator.calculateFrictionCD: Cf itself is upstream's below M 0.9 (Van Driest II
		// only blends in above it), but the Reynolds number moves with the atmosphere model below, and
		// the body form factor is new. The boundary layer is fully turbulent, as upstream's (the
		// corpus-sized laminar-run haircut is off since 2026-11, AblationConfig.laminarRunHaircut).
		String reynolds = "Reynolds number from Sutherland's-law viscosity and the ideal-gas speed of sound "
				+ "(U.S. Standard Atmosphere 1976) instead of upstream's linear fits";
		String bodyFriction = "Hoerner (1965) Eq. 6-21 body form factor 1 + 1.5/(L/d)^1.5 + 7/(L/d)^3 "
				+ "replacing upstream's 1 + 1/(2 L/R); " + reynolds;
		DRAG_ALLOWLIST.put("NoseCone|CDfriction", new Allowance(bodyFriction, 0));
		DRAG_ALLOWLIST.put("BodyTube|CDfriction", new Allowance(bodyFriction, 0));
		DRAG_ALLOWLIST.put("Transition|CDfriction", new Allowance(bodyFriction, 0));
		String ownChord = "fin Cf and roughness cut-off 0.032 (k/l)^0.2 at the fin's own chord length l "
				+ "rather than the rocket length (component build-up, Raymer Sec. 12.5.3, DATCOM 4.1.5.1; "
				+ "Barrowman 1967 evaluates fin friction at the fin chord Reynolds number)";
		String finFriction = "fin-body junction drag D/q = t^2 max(0, 0.75 t/c - 0.0003/(t/c)^2) per fin, "
				+ "Hoerner (1965) p. 8-10 Eq. 12 floored at zero (FinSetCalc.junctionDragArea); " + ownChord
				+ "; " + reynolds;
		DRAG_ALLOWLIST.put("TrapezoidFinSet|CDfriction", new Allowance(finFriction, 0));
		DRAG_ALLOWLIST.put("FreeformFinSet|CDfriction", new Allowance(finFriction, 0));
		DRAG_ALLOWLIST.put("EllipticalFinSet|CDfriction", new Allowance(finFriction, 0));
		DRAG_ALLOWLIST.put("TubeFinSet|CDfriction", new Allowance(ownChord + "; " + reynolds, 0));
		// TubeCalc internal-flow pressure drop (Swamee-Jain friction factor) depends on Re only.
		String tubeInterior = "tube interior Darcy-Weisbach loss sees the new " + reynolds;
		DRAG_ALLOWLIST.put("LaunchLug|CDpressure", new Allowance(tubeInterior, 0));
		DRAG_ALLOWLIST.put("TubeFinSet|CDpressure", new Allowance(tubeInterior, 0));
		// RailButtonCalc keeps upstream's face coefficients (Gowen & Perkins cylinder Cd times the stagnation
		// factor) but integrates them over a 1/7-power turbulent boundary layer instead of taking the mean
		// speed of a linear profile.
		DRAG_ALLOWLIST.put("RailButton|CDpressure", new Allowance("button face immersed in the 1/7-power "
				+ "turbulent boundary layer (Hoerner 1965 p. 5-6 Eq. 9 q_eff ~ 0.75 (h/delta)^(1/3); 1/7-power profile with Crocco-Busemann "
				+ "temperature as in BarrowmanDragCalculator.boundaryLayerImmersedCd), Van Driest II boundary-layer thickness, replacing upstream's mean Mach of a "
				+ "linear profile (RailButtonCalc.calculateImmersedPressureCD); " + reynolds, 0));
		// Base drag coefficient itself is upstream's 0.12 + 0.13 M^2 below M 0.85; only these multiply it.
		// The finned-body base augmentation is zero below M 1.3 by default (Hart, NACA RM L52E06: fins at the
		// base lower the subsonic base drag), so a body tube's subsonic base drag is upstream's; the entry
		// stays for the optional subsonic augmentation (AblationConfig.finnedBaseSubsonicAugmentation).
		DRAG_ALLOWLIST.put("BodyTube|CDbase", new Allowance("finned-body base drag augmentation, Spahr & Dickey "
				+ "(NACA TN 2360) and ADA636861 Basic Finner, zero below M 1.3 by default (calculateFinnedBaseAugmentation)", 0.2));
		DRAG_ALLOWLIST.put("Transition|CDbase", new Allowance("boattail base-pressure factor, Viswanath (1996) "
				+ "Prog. Aerospace Sci. 32 (calculateViswanathBoattailFactor), active at every Mach", 0));
		// FinSetCalc.calculateComponentBaseCD: same blunt trailing-edge area as upstream, new coefficient.
		String finBase = "blunt fin trailing edge charged as a two-dimensional base: Hoerner (1965) Eq. 3-39 "
				+ "C_DB = 0.135 C_fB^(-1/3), C_fB the fin's own skin friction on the base area, capped at the "
				+ "flight level of Morrow & Katz NACA TN 3548 Fig. 6, instead of upstream's axisymmetric "
				+ "0.12 + 0.13 M^2 (TwoDimensionalBaseDrag)";
		DRAG_ALLOWLIST.put("TrapezoidFinSet|CDbase", new Allowance(finBase, 0));
		DRAG_ALLOWLIST.put("FreeformFinSet|CDbase", new Allowance(finBase, 0));
		DRAG_ALLOWLIST.put("EllipticalFinSet|CDbase", new Allowance(finBase, 0));
	}

	static final Set<String> ASSEMBLY_TYPES = Set.of("TOTAL", "Rocket", "AxialStage", "ParallelStage",
			"PodSet", "BodyComponent");

	static final String GOLDEN = "/upstream-golden/subsonic_aero.csv";
	static final String PINNED = "/upstream-golden/subsonic_fork_deltas.csv";
	static final String[] STABILITY = { "CN", "CNa", "CPx", "Cm" };
	static final String[] TERMS = { "CDfriction", "CDpressure", "CDbase" };
	static final String[] DRAG = { "CD", "CDfriction", "CDpressure", "CDbase" };

	@BeforeAll
	public static void setup() {
		Injector injector = Guice.createInjector(Modules.override(new ServicesForTesting()).with(new AbstractModule() {
			@Override
			protected void configure() {
				bind(ThrustCurveMotorSetDatabase.class).toInstance(new ThrustCurveMotorSetDatabase());
				bind(MotorDatabase.class).to(ThrustCurveMotorSetDatabase.class);
			}
		}), new PluginModule());
		Application.setInjector(injector);
	}

	@Test
	public void subsonicResultsMatchUpstreamOrPinnedDeltas() throws Exception {
		List<SubsonicParityCases.Row> golden = readResource(GOLDEN);
		Map<String, SubsonicParityCases.Row> fork = new HashMap<>();
		for (String name : SubsonicParityCases.allRocketNames()) {
			for (SubsonicParityCases.Row r : SubsonicParityCases.compute(name, SubsonicParityCases.loadRocket(name))) {
				fork.put(r.key(), r);
			}
		}

		String writeTo = System.getenv("PARITY_WRITE_DELTAS");
		if (writeTo != null) {
			try (Writer w = Files.newBufferedWriter(Paths.get(writeTo), StandardCharsets.UTF_8)) {
				SubsonicParityCases.writeCsv(pinnableDeltas(golden, fork), w);
			}
		}
		Map<String, SubsonicParityCases.Row> pinned = new HashMap<>();
		for (SubsonicParityCases.Row r : readResource(PINNED)) {
			pinned.put(r.key(), r);
		}

		Report report = new Report();
		Set<String> casesWithComponentFailures = new HashSet<>();
		// "case|quantity" where a component carries an allow-listed stability change; the assemblies of
		// that case inherit it, so their stability is checked after every component row is seen.
		Set<String> allowedStabilityChanges = new HashSet<>();
		List<SubsonicParityCases.Row> assemblies = new ArrayList<>();
		for (SubsonicParityCases.Row up : golden) {
			SubsonicParityCases.Row fk = fork.get(up.key());
			if (fk == null || !fk.compType.equals(up.compType)) {
				report.add("MISSING", up, "row", Double.NaN, Double.NaN, "fork has no matching component row");
				casesWithComponentFailures.add(caseKey(up));
				continue;
			}
			int before = report.count();
			checkTermSum(up, fk, report);
			if (ASSEMBLY_TYPES.contains(up.compType)) {
				assemblies.add(up);
			} else {
				checkStability(up, fk, report, allowedStabilityChanges);
				checkComponentTerms(up, fk, pinned.get(up.key()), report);
			}
			if (report.count() > before && !ASSEMBLY_TYPES.contains(up.compType)) {
				casesWithComponentFailures.add(caseKey(up));
			}
		}
		for (SubsonicParityCases.Row up : assemblies) {
			checkStability(up, fork.get(up.key()), report, allowedStabilityChanges);
		}
		for (SubsonicParityCases.Row up : assemblies) {
			if (!casesWithComponentFailures.contains(caseKey(up))) {
				SubsonicParityCases.Row pin = pinned.get(up.key());
				for (String q : DRAG) {
					checkPinned(up, fork.get(up.key()), pin, q, report);
				}
			}
		}

		if (report.count() > 0) {
			fail(report.render());
		}
	}

	private static void checkStability(SubsonicParityCases.Row up, SubsonicParityCases.Row fk, Report report,
			Set<String> allowedChanges) {
		if (up.alphaDeg > STABILITY_MAX_ALPHA_DEG || up.mach > STABILITY_MAX_MACH) {
			return;
		}
		boolean assembly = ASSEMBLY_TYPES.contains(up.compType);
		for (String q : STABILITY) {
			if (close(up.get(q), fk.get(q))) {
				continue;
			}
			String inherited = caseKey(up) + "|" + q;
			Allowance allowance = STABILITY_ALLOWLIST.get(up.compType + "|" + q);
			if (assembly ? allowedChanges.contains(inherited) : allowance != null && up.mach >= allowance.minMach) {
				allowedChanges.add(inherited);
			} else {
				report.add("STABILITY", up, q, up.get(q), fk.get(q), assembly ? "no allow-listed component change" : "");
			}
		}
	}

	private static void checkTermSum(SubsonicParityCases.Row up, SubsonicParityCases.Row fk, Report report) {
		if (close(up.get("CD"), termSum(up)) && !close(fk.get("CD"), termSum(fk))) {
			report.add("TERM_SUM", up, "CD-(f+p+b)", up.get("CD") - termSum(up), fk.get("CD") - termSum(fk),
					"CD carries drag that is in no term");
		}
	}

	private static void checkComponentTerms(SubsonicParityCases.Row up, SubsonicParityCases.Row fk,
			SubsonicParityCases.Row pin, Report report) {
		for (String q : TERMS) {
			if (close(up.get(q), fk.get(q))) {
				continue;
			}
			Allowance allowance = DRAG_ALLOWLIST.get(up.compType + "|" + q);
			if (allowance == null || up.mach < allowance.minMach) {
				report.add("REGRESSION", up, q, up.get(q), fk.get(q),
						allowance == null ? "not allow-listed" : "allow-listed only from M " + allowance.minMach);
			} else {
				checkPinned(up, fk, pin, q, report);
			}
		}
	}

	private static void checkPinned(SubsonicParityCases.Row up, SubsonicParityCases.Row fk,
			SubsonicParityCases.Row pin, String q, Report report) {
		double delta = fk.get(q) - up.get(q);
		double expected = pin == null ? 0 : pin.get(q);
		if (!close(up.get(q) + expected, fk.get(q))) {
			report.add("DRIFT", up, q, up.get(q), fk.get(q),
					String.format(Locale.ROOT, "delta %.6g, pinned %.6g", delta, expected));
		}
	}

	private static double termSum(SubsonicParityCases.Row r) {
		return r.get("CDfriction") + r.get("CDpressure") + r.get("CDbase");
	}

	private static String caseKey(SubsonicParityCases.Row r) {
		return r.rocket + "|" + r.mach + "|" + r.alphaDeg;
	}

	private static boolean close(double a, double b) {
		double d = Math.abs(a - b);
		return d <= ABS_TOL || d <= REL_TOL * Math.max(Math.abs(a), Math.abs(b));
	}

	/**
	 * Fork-minus-upstream deltas in golden order, restricted to what may legitimately differ: allow-listed
	 * component terms (and the component CD they sum to) and assembly drag. This is the pinned-file format.
	 */
	private static List<SubsonicParityCases.Row> pinnableDeltas(List<SubsonicParityCases.Row> golden,
			Map<String, SubsonicParityCases.Row> fork) {
		List<SubsonicParityCases.Row> out = new ArrayList<>();
		for (SubsonicParityCases.Row up : golden) {
			SubsonicParityCases.Row fk = fork.get(up.key());
			if (fk == null) {
				continue;
			}
			boolean assembly = ASSEMBLY_TYPES.contains(up.compType);
			double[] d = new double[up.values.length];
			boolean any = false;
			for (int i = 0; i < d.length; i++) {
				String q = SubsonicParityCases.QUANTITIES[i];
				Allowance allowance = DRAG_ALLOWLIST.get(up.compType + "|" + q);
				boolean pinnable = assembly ? List.of(DRAG).contains(q)
						: allowance != null && up.mach >= allowance.minMach;
				if (pinnable && !close(up.values[i], fk.values[i])) {
					d[i] = fk.values[i] - up.values[i];
					any = true;
				}
			}
			if (any) {
				out.add(new SubsonicParityCases.Row(up.rocket, up.mach, up.alphaDeg, up.compIndex, up.compType,
						up.compName, d));
			}
		}
		return out;
	}

	private static List<SubsonicParityCases.Row> readResource(String name) throws IOException {
		try (InputStream is = SubsonicUpstreamParityTest.class.getResourceAsStream(name)) {
			if (is == null) {
				throw new IOException("missing test resource " + name);
			}
			return SubsonicParityCases.readCsv(new BufferedReader(new InputStreamReader(is, StandardCharsets.UTF_8)));
		}
	}

	/** Failures grouped by (check, compType|quantity) for a readable summary table. */
	private static final class Report {
		private static final int MAX_DETAIL_LINES = 80;

		private static final class Group {
			int cases;
			double maxAbs;
			double maxRel;
			String worst = "";
			final Set<String> rockets = new TreeSet<>();
			final Set<Double> machs = new TreeSet<>();
		}

		private final Map<String, Group> groups = new TreeMap<>();
		private final List<String> details = new ArrayList<>();

		int count() {
			return details.size();
		}

		void add(String check, SubsonicParityCases.Row up, String quantity, double upstream, double fork,
				String note) {
			String where = String.format(Locale.ROOT, "%s M%.1f a%.0f #%d %s '%s'", up.rocket, up.mach,
					up.alphaDeg, up.compIndex, up.compType, up.compName);
			details.add(String.format(Locale.ROOT, "%-10s %s %s upstream=%.9g fork=%.9g %s", check, where,
					quantity, upstream, fork, note));
			Group g = groups.computeIfAbsent(String.format(Locale.ROOT, "%-10s %s|%s", check, up.compType,
					quantity), k -> new Group());
			g.cases++;
			g.rockets.add(up.rocket.replace(".ork", ""));
			g.machs.add(up.mach);
			double abs = Math.abs(fork - upstream);
			if (!(abs <= g.maxAbs)) {
				g.maxAbs = abs;
				g.worst = String.format(Locale.ROOT, "%s M%.1f a%.0f %.6g -> %.6g", up.rocket.replace(".ork", ""),
						up.mach, up.alphaDeg, upstream, fork);
			}
			if (Math.abs(upstream) > ABS_TOL) {
				g.maxRel = Math.max(g.maxRel, abs / Math.abs(upstream));
			}
		}

		String render() {
			StringBuilder sb = new StringBuilder();
			sb.append(details.size()).append(" subsonic parity failures vs upstream\n");
			sb.append(String.format(Locale.ROOT, "%-40s %6s %10s %10s  %-22s %s%n", "check / compType|quantity",
					"cases", "max|d|", "max rel", "Mach", "worst case (rockets)"));
			for (Map.Entry<String, Group> e : groups.entrySet()) {
				Group g = e.getValue();
				sb.append(String.format(Locale.ROOT, "%-40s %6d %10.3g %10.3g  %-22s %s (%s)%n", e.getKey(), g.cases,
						g.maxAbs, g.maxRel, g.machs, g.worst, String.join("; ", g.rockets)));
			}
			sb.append('\n');
			sb.append(String.join("\n", details.subList(0, Math.min(MAX_DETAIL_LINES, details.size()))));
			return sb.toString();
		}
	}
}
