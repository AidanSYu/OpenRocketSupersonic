package info.openrocket.core.compare;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.io.PrintWriter;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import info.openrocket.core.campaign.AeroProbe;
import info.openrocket.core.campaign.RandomRocketFactory;

/**
 * OpenRocket Plus only: checks that the shared fuzz harness reproduces OpenRocket Plus's own
 * campaign ({@code info.openrocket.core.campaign}) exactly.
 * <ol>
 * <li>For seeds base..base+specSeeds-1: the harness factory builds the same rocket as
 * RandomRocketFactory (identical spec and feature strings).</li>
 * <li>For seeds base..base+sweepSeeds-1: every coefficient of the fine Mach sweep at alpha 0 and of
 * an alpha/roll grid is bitwise identical between FuzzAeroProbe and AeroProbe.</li>
 * <li>For seeds base..base+rowSeeds-1: AeroFuzzCampaignTest.runRocket (package-private, called
 * reflectively) and FuzzCampaignTest.runRocket produce identical rocket and finding rows (all
 * columns except the timing).</li>
 * </ol>
 * Run with {@code -PcompareFuzzCrossCheck=1 [-PcompareFuzzSpecSeeds=2000 -PcompareFuzzSweepSeeds=40
 * -PcompareFuzzRowSeeds=12]}.
 */
public class FuzzOrpCrossCheckTest {

	@BeforeAll
	static void setup() {
		Compat.installInjector(false, List.of());
	}

	static Object get(Object o, String name) throws Exception {
		Field f = o.getClass().getDeclaredField(name);
		f.setAccessible(true);
		return f.get(o);
	}

	static String fmtRows(Object r) throws Exception {
		StringBuilder sb = new StringBuilder();
		double[] wj = (double[]) get(r, "worstJump"), wm = (double[]) get(r, "worstJumpMach");
		Object crash = get(r, "crash");
		sb.append(CompareEnv.fmt("%d\t%d\t%d\t%.5f\t%.3f\t%.5f\t%.3f\t%.5f\t%.3f\t%.5f\t%.3f\t%s\t%s\t%s\n",
				get(r, "seed"), get(r, "evals"), ((List<?>) get(r, "findings")).size(), wj[0], wm[0], wj[1], wm[1], wj[2],
				wm[2], wj[3], wm[3], crash == null ? "" : crash, get(r, "features"), get(r, "spec")));
		for (Object f : (List<?>) get(r, "findings")) {
			sb.append(CompareEnv.fmt("%s\t%s\t%.4f\t%.4f\t%.1f\t%.1f\t%.8g\t%.8g\t%.6g\t%s\t%s\t%.3f\t%s\t%s\n",
					get(f, "check"), get(f, "quantity"), get(f, "machA"), get(f, "machB"), get(f, "aoaDeg"),
					get(f, "rollDeg"), get(f, "valueA"), get(f, "valueB"), get(f, "rel"), get(f, "kind"),
					get(f, "component"), get(f, "share"), get(f, "subpart"), get(f, "detail")));
		}
		return sb.toString();
	}

	static boolean same(AeroProbe.Sample a, FuzzAeroProbe.Sample b) {
		return Double.compare(a.cd, b.cd) == 0 && Double.compare(a.cn, b.cn) == 0 && Double.compare(a.cna, b.cna) == 0
				&& Double.compare(a.xcp, b.xcp) == 0 && Double.compare(a.cm, b.cm) == 0
				&& Double.compare(a.cmq, b.cmq) == 0 && Double.compare(a.cside, b.cside) == 0
				&& Double.compare(a.croll, b.croll) == 0 && a.clamped == b.clamped && a.threw == b.threw;
	}

	@Test
	void crossCheck() throws Exception {
		assumeTrue(CompareEnv.setting("fuzzCrossCheck", null) != null, "set -PcompareFuzzCrossCheck=1");
		long base = Long.parseLong(CompareEnv.setting("fuzzSeed", "1000000"));
		int specSeeds = Integer.parseInt(CompareEnv.setting("fuzzSpecSeeds", "2000"));
		int sweepSeeds = Integer.parseInt(CompareEnv.setting("fuzzSweepSeeds", "40"));
		int rowSeeds = Integer.parseInt(CompareEnv.setting("fuzzRowSeeds", "12"));
		List<String> problems = new ArrayList<>();
		int hexagonal = 0;

		for (int i = 0; i < specSeeds; i++) {
			long seed = base + i;
			RandomRocketFactory.Built a = RandomRocketFactory.build(seed);
			FuzzRandomRocketFactory.Built b = FuzzRandomRocketFactory.build(seed);
			if (!a.spec.equals(b.spec) || !a.features.equals(b.features) || Double.compare(a.length, b.length) != 0
					|| !b.substitutions.isEmpty()) {
				problems.add("spec differs for seed " + seed);
			}
			if (b.features.contains("fins:HEXAGONAL")) {
				hexagonal++;
			}
		}

		long points = 0;
		double[] machs = FuzzCampaignTest.fineMachGrid();
		for (int i = 0; i < sweepSeeds; i++) {
			long seed = base + i;
			AeroProbe pa = new AeroProbe(RandomRocketFactory.build(seed).rocket.getSelectedConfiguration());
			FuzzAeroProbe pb = new FuzzAeroProbe(FuzzRandomRocketFactory.build(seed).rocket.getSelectedConfiguration());
			int bad = 0;
			for (double m : machs) {
				bad += same(pa.eval(m, 0, 0), pb.eval(m, 0, 0)) ? 0 : 1;
				points++;
			}
			for (double m : FuzzCampaignTest.AOA_MACHS) {
				for (double th : FuzzCampaignTest.ROLLS_DEG) {
					for (int aDeg = -20; aDeg <= 180; aDeg += 5) {
						double a = Math.toRadians(aDeg), t = Math.toRadians(th);
						bad += same(pa.eval(m, a, t), pb.eval(m, a, t)) ? 0 : 1;
						points++;
					}
				}
			}
			if (bad > 0) {
				problems.add(bad + " sample(s) differ for seed " + seed);
			}
		}

		Method orp = Class.forName("info.openrocket.core.campaign.AeroFuzzCampaignTest").getDeclaredMethod("runRocket",
				long.class);
		orp.setAccessible(true);
		int rowsCompared = 0;
		for (int i = 0; i < rowSeeds; i++) {
			long seed = base + i;
			String a = fmtRows(orp.invoke(null, seed));
			String b = fmtRows(FuzzCampaignTest.runRocket(seed));
			rowsCompared += a.split("\n").length;
			if (!a.equals(b)) {
				problems.add("rows differ for seed " + seed + ":\nORP campaign:\n" + a + "harness:\n" + b);
			}
		}

		try (PrintWriter w = CompareEnv.writer("fuzz-crosscheck.txt")) {
			w.println(CompareEnv.fmt("specSeeds=%d (with HEXAGONAL fins: %d) sweepSeeds=%d bitwisePoints=%d rowSeeds=%d "
					+ "rowsCompared=%d problems=%d", specSeeds, hexagonal, sweepSeeds, points, rowSeeds, rowsCompared,
					problems.size()));
			for (String p : problems) {
				w.println(p);
			}
		}
		assertEquals(List.of(), problems);
	}
}
