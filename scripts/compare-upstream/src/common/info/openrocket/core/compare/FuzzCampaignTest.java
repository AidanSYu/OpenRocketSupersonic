package info.openrocket.core.compare;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.SplittableRandom;
import java.util.TreeMap;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.IntFunction;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import info.openrocket.core.rocketcomponent.FlightConfiguration;

/**
 * Random-rocket aerodynamic fuzz campaign, shared between stock OpenRocket and OpenRocket Plus.
 * A port of OpenRocket Plus's {@code campaign.AeroFuzzCampaignTest} (same seeds, same rockets,
 * same checks, same 3 % continuity criterion and STEP/STEEP classification); differences in
 * available API go through {@link FuzzCompat}. For each rocket:
 * <ol>
 * <li>Mach 0.01-10 at alpha = 0 on a 0.002 grid: CD, CNa, CP (as the moment slope CNa xCP / L)
 * and Cmq continuity;</li>
 * <li>alpha 0-20 deg, 90-180 deg and two negative angles at 13 Mach numbers and three roll
 * angles: sign, monotonicity, CP bounds;</li>
 * <li>re-evaluation of random points on a freshly built rocket with a fresh calculator
 * (determinism / cache-history independence).</li>
 * </ol>
 * In addition to the original's outputs it records, per rocket, the CPU time of the evaluation
 * phases (thread CPU; excludes rocket building and finding attribution), the uncompressed number
 * of continuity findings per quantity and kind, every continuity finding (uncompressed), and the
 * substitutions made for stock OpenRocket.
 *
 * <p>Run with {@code -PcompareFuzzRockets=2000 [-PcompareFuzzSeed=1000000] [-PcompareThreads=5]
 * [-PcompareFuzzFirst=0]} (index range [first, first+rockets) of seeds base+index). Skipped
 * unless compareFuzzRockets is set.
 */
public class FuzzCampaignTest {

	static final double[] AOA_MACHS = { 0.05, 0.3, 0.8, 0.95, 1.0, 1.05, 1.2, 1.5, 2.0, 3.0, 5.0, 8.0, 10.0 };
	static final double[] ROLLS_DEG = { 0, 30, 45 };
	static final double FINE_STEP = 0.002;
	static final double JUMP = 0.03;
	static final double CNA_FLOOR = 0.5;
	static final String[] Q = { "CD", "CNa", "xCP", "Cmq" };

	@BeforeAll
	static void setup() {
		Compat.installInjector(false, List.of());
		quietLogging();
	}

	/**
	 * Root log level WARN in both programs. OpenRocket Plus's test logback configuration already
	 * sets it; stock OpenRocket has no test logback configuration, so logback's default (DEBUG to
	 * the console) applies there and per-evaluation debug lines (e.g. TubeFinSetCalc) flood the
	 * Gradle daemon and distort the speed comparison. Done by reflection: stock's core module does
	 * not read logback.
	 */
	static void quietLogging() {
		try {
			Object root = org.slf4j.LoggerFactory.getLogger(org.slf4j.Logger.ROOT_LOGGER_NAME);
			Class<?> level = Class.forName("ch.qos.logback.classic.Level");
			root.getClass().getMethod("setLevel", level).invoke(root, level.getField("WARN").get(null));
		} catch (Exception e) {
			System.out.println("[fuzz] could not set the log level: " + e);
		}
	}

	static double[] fineMachGrid() {
		int n = (int) Math.round((10.0 - 0.01) / FINE_STEP) + 1;
		double[] m = new double[n];
		for (int i = 0; i < n; i++) {
			m[i] = Math.round((0.01 + i * FINE_STEP) * 1e6) / 1e6;
		}
		return m;
	}

	static final class Finding {
		final String check, quantity, detail;
		final double machA, machB, aoaDeg, rollDeg, valueA, valueB, rel;
		String kind = "", component = "", subpart = "";
		double share = Double.NaN;

		Finding(String check, String quantity, double machA, double machB, double aoaDeg, double rollDeg,
				double valueA, double valueB, double rel, String detail) {
			this.check = check;
			this.quantity = quantity;
			this.machA = machA;
			this.machB = machB;
			this.aoaDeg = aoaDeg;
			this.rollDeg = rollDeg;
			this.valueA = valueA;
			this.valueB = valueB;
			this.rel = rel;
			this.detail = detail;
		}
	}

	static final class Result {
		long seed;
		String features, spec;
		int evals;
		double seconds;
		double[] worstJump = new double[4];
		double[] worstJumpMach = new double[4];
		List<Finding> findings = new ArrayList<>();
		String crash;
		// --- additions of the comparison harness
		String substitutions = "";
		double cpuSeconds, evalCpuSeconds;
		/** Uncompressed continuity findings per quantity: [k][0] STEP, [k][1] STEEP. */
		int[][] continuity = new int[4][2];
		/** Uncompressed count of every other finding, keyed "check|quantity". */
		Map<String, Integer> counts = new TreeMap<>();
		/** Every continuity finding (uncompressed). */
		List<Finding> rawContinuity = new ArrayList<>();
	}

	static double qc(FuzzAeroProbe.Sample s, int k, double L) {
		return k == 2 ? s.cna * s.xcp / L : q(s, k);
	}

	static double continuityScale(FuzzAeroProbe.Sample s0, FuzzAeroProbe.Sample s1, int k, double a, double c) {
		if (k == 1 || k == 2) {
			return Math.max(CNA_FLOOR, Math.max(Math.abs(s0.cna), Math.abs(s1.cna)));
		}
		return Math.max(Math.abs(a), Math.abs(c));
	}

	static double q(FuzzAeroProbe.Sample s, int k) {
		switch (k) {
			case 0:
				return s.cd;
			case 1:
				return s.cna;
			case 2:
				return s.xcp;
			default:
				return s.cmq;
		}
	}

	// Thread CPU time through reflection: stock OpenRocket's core module does not read
	// java.management, so the harness cannot import it there.
	private static final Object THREAD_BEAN;
	private static final java.lang.reflect.Method THREAD_CPU;
	static {
		Object bean = null;
		java.lang.reflect.Method m = null;
		try {
			bean = Class.forName("java.lang.management.ManagementFactory").getMethod("getThreadMXBean").invoke(null);
			m = Class.forName("java.lang.management.ThreadMXBean").getMethod("getCurrentThreadCpuTime");
		} catch (Exception e) {
			System.out.println("[fuzz] thread CPU time unavailable: " + e);
		}
		THREAD_BEAN = bean;
		THREAD_CPU = m;
	}

	static long threadCpuNanos() {
		try {
			return THREAD_CPU == null ? 0L : (Long) THREAD_CPU.invoke(THREAD_BEAN);
		} catch (Exception e) {
			return 0L;
		}
	}

	static Result runRocket(long seed) {
		Result res = new Result();
		res.seed = seed;
		long t0 = System.nanoTime();
		long c0 = threadCpuNanos();
		long evalCpu = 0;
		try {
			FuzzRandomRocketFactory.Built b = FuzzRandomRocketFactory.build(seed);
			res.features = String.join(" ", b.features);
			res.spec = b.spec;
			res.substitutions = String.join(" ", b.substitutions);
			FlightConfiguration cfg = b.rocket.getSelectedConfiguration();
			FuzzAeroProbe probe = new FuzzAeroProbe(cfg);
			double L = Math.max(b.length, 1e-6);
			long e0 = threadCpuNanos();

			// ---------------------------------------------------------------- 1. fine Mach sweep
			double[] machs = fineMachGrid();
			FuzzAeroProbe.Sample[] s = new FuzzAeroProbe.Sample[machs.length];
			for (int i = 0; i < machs.length; i++) {
				s[i] = probe.eval(machs[i], 0, 0);
				res.evals++;
				checkPoint(res, s[i], L, true);
			}
			for (int k = 0; k < 4; k++) {
				for (int i = 1; i < machs.length; i++) {
					double a = qc(s[i - 1], k, L), c = qc(s[i], k, L);
					if (!Double.isFinite(a) || !Double.isFinite(c)) {
						continue;
					}
					double scale = continuityScale(s[i - 1], s[i], k, a, c);
					if (scale < 1e-9) {
						continue;
					}
					double rel = Math.abs(c - a) / scale;
					if (rel > res.worstJump[k]) {
						res.worstJump[k] = rel;
						res.worstJumpMach[k] = machs[i];
					}
					boolean lowMach = machs[i - 1] < 0.05;
					if (rel > JUMP) {
						double prev = (i >= 2) ? qc(s[i - 1], k, L) - qc(s[i - 2], k, L) : Double.NaN;
						double next = (i + 1 < machs.length) ? qc(s[i + 1], k, L) - qc(s[i], k, L) : Double.NaN;
						double neighbours = Double.isNaN(prev) ? next : Double.isNaN(next) ? prev : 0.5 * (prev + next);
						double irregular = Math.abs((c - a) - neighbours) / scale;
						Finding f = new Finding("continuity", Q[k], machs[i - 1], machs[i], 0, 0, a, c, rel,
								CompareEnv.fmt("irregularity=%.4f", irregular));
						f.kind = irregular > 0.5 * rel ? "STEP" : "STEEP";
						if (!lowMach || irregular > JUMP) {
							res.findings.add(f);
							res.rawContinuity.add(f);
							res.continuity[k][f.kind.equals("STEP") ? 0 : 1]++;
						}
					}
				}
			}
			double cna2 = s[index(machs, 2.0)].cna, cna10 = s[machs.length - 1].cna;
			if (Double.isFinite(cna2) && Double.isFinite(cna10) && cna10 > 1.10 * cna2 && cna2 > 0) {
				res.findings.add(new Finding("monotonic", "CNa(M10)>CNa(M2)", 2.0, 10.0, 0, 0, cna2, cna10,
						cna10 / cna2 - 1, ""));
			}

			// ---------------------------------------------------------------- 2. AoA / roll sweep
			List<Double> aoas = new ArrayList<>();
			for (int a = 0; a <= 20; a++) {
				aoas.add((double) a);
			}
			for (int a = 90; a <= 180; a += 10) {
				aoas.add((double) a);
			}
			aoas.add(-5.0);
			aoas.add(-20.0);
			for (double m : AOA_MACHS) {
				for (double rollDeg : ROLLS_DEG) {
					double prevCn = Double.NaN, prevCd = Double.NaN;
					for (double aDeg : aoas) {
						FuzzAeroProbe.Sample p = probe.eval(m, Math.toRadians(aDeg), Math.toRadians(rollDeg));
						res.evals++;
						checkPoint(res, p, L, aDeg >= 0 && aDeg <= 20);
						if (aDeg > 0 && aDeg < 90 && p.cn < -1e-6) {
							res.findings.add(new Finding("sign", "CN<0", m, m, aDeg, rollDeg, p.cn, p.cna, 0, ""));
						}
						if (aDeg >= 1 && aDeg <= 20) {
							if (aDeg <= 15 && Double.isFinite(prevCn) && p.cn < prevCn - 0.03 * Math.abs(prevCn)
									&& Math.abs(prevCn) > 1e-6) {
								res.findings.add(new Finding("monotonic", "CN(alpha) decreasing", m, m, aDeg, rollDeg,
										prevCn, p.cn, (prevCn - p.cn) / Math.abs(prevCn), ""));
							}
							if (Double.isFinite(prevCd) && p.cd < prevCd * 0.97) {
								res.findings.add(new Finding("monotonic", "CD(alpha) decreasing", m, m, aDeg, rollDeg,
										prevCd, p.cd, (prevCd - p.cd) / prevCd, ""));
							}
						}
						if (aDeg >= 0 && aDeg <= 20) {
							prevCn = p.cn;
							prevCd = p.cd;
						}
					}
				}
			}

			// ---------------------------------------------------------------- 3. determinism
			SplittableRandom r = new SplittableRandom(seed ^ 0x5EEDL);
			FuzzRandomRocketFactory.Built b2 = FuzzRandomRocketFactory.build(seed);
			for (int k = 0; k < 12; k++) {
				double m = (k < 6) ? machs[r.nextInt(machs.length)] : AOA_MACHS[r.nextInt(AOA_MACHS.length)];
				double aDeg = (k < 6) ? 0 : r.nextInt(21);
				double th = (k < 6) ? 0 : ROLLS_DEG[r.nextInt(3)];
				FuzzAeroProbe.Sample inSweep;
				if (k < 6) {
					inSweep = s[index(machs, m)];
				} else {
					inSweep = probe.eval(m, Math.toRadians(aDeg), Math.toRadians(th));
				}
				FuzzAeroProbe fresh = new FuzzAeroProbe(b2.rocket.getSelectedConfiguration());
				FuzzAeroProbe.Sample once = fresh.eval(m, Math.toRadians(aDeg), Math.toRadians(th));
				FuzzAeroProbe.Sample twice = fresh.eval(m, Math.toRadians(aDeg), Math.toRadians(th));
				res.evals += 3;
				if (!once.sameAs(twice)) {
					res.findings.add(new Finding("determinism", "repeat-same-calculator", m, m, aDeg, th, once.cd,
							twice.cd, 0, once + " | " + twice));
				}
				if (!once.sameAs(inSweep)) {
					res.findings.add(new Finding("determinism", "history-dependent", m, m, aDeg, th, inSweep.cd,
							once.cd, relDiff(inSweep, once), "sweep: " + inSweep + " | fresh: " + once));
				}
			}
			evalCpu = threadCpuNanos() - e0;

			for (Finding f : res.findings) {
				if (!f.check.equals("continuity")) {
					res.counts.merge(f.check + "|" + f.quantity, 1, Integer::sum);
				}
			}
			res.findings = compress(res.findings);
			// ---------------------------------------------------------------- attribution
			for (Finding f : res.findings) {
				if (f.check.equals("continuity") || f.check.equals("determinism")) {
					attribute(probe, f, L);
				}
			}
		} catch (Throwable t) {
			res.crash = t.getClass().getSimpleName() + ": " + t.getMessage();
			StackTraceElement[] st = t.getStackTrace();
			if (st.length > 0) {
				res.crash += " @ " + st[0];
			}
		}
		res.seconds = (System.nanoTime() - t0) * 1e-9;
		res.cpuSeconds = (threadCpuNanos() - c0) * 1e-9;
		res.evalCpuSeconds = evalCpu * 1e-9;
		return res;
	}

	static List<Finding> compress(List<Finding> in) {
		Map<String, List<Finding>> groups = new LinkedHashMap<>();
		for (Finding f : in) {
			groups.computeIfAbsent(f.check + "|" + f.quantity, k -> new ArrayList<>()).add(f);
		}
		List<Finding> out = new ArrayList<>();
		for (List<Finding> g : groups.values()) {
			if (g.get(0).check.equals("continuity")) {
				g.sort((x, y) -> Double.compare(y.rel, x.rel));
				out.addAll(g.subList(0, Math.min(12, g.size())));
				continue;
			}
			Finding first = g.get(0);
			double mlo = Double.MAX_VALUE, mhi = -Double.MAX_VALUE, alo = Double.MAX_VALUE, ahi = -Double.MAX_VALUE;
			for (Finding f : g) {
				mlo = Math.min(mlo, f.machA);
				mhi = Math.max(mhi, f.machB);
				alo = Math.min(alo, f.aoaDeg);
				ahi = Math.max(ahi, f.aoaDeg);
			}
			Finding c = new Finding(first.check, first.quantity, first.machA, first.machB, first.aoaDeg, first.rollDeg,
					first.valueA, first.valueB, first.rel, CompareEnv.fmt("count=%d M[%.3f,%.3f] a[%.0f,%.0f] first: %s",
							g.size(), mlo, mhi, alo, ahi, first.detail));
			c.kind = first.kind;
			out.add(c);
		}
		return out;
	}

	static double relDiff(FuzzAeroProbe.Sample a, FuzzAeroProbe.Sample b) {
		double m = 0;
		for (int k = 0; k < 4; k++) {
			double x = q(a, k), y = q(b, k);
			double sc = Math.max(Math.abs(x), Math.abs(y));
			if (sc > 0 && Double.isFinite(sc)) {
				m = Math.max(m, Math.abs(x - y) / sc);
			}
		}
		return m;
	}

	static int index(double[] grid, double m) {
		int best = 0;
		for (int i = 1; i < grid.length; i++) {
			if (Math.abs(grid[i] - m) < Math.abs(grid[best] - m)) {
				best = i;
			}
		}
		return best;
	}

	static void checkPoint(Result res, FuzzAeroProbe.Sample p, double L, boolean smallAoa) {
		double aDeg = Math.toDegrees(p.aoa), th = Math.toDegrees(p.theta);
		if (p.threw) {
			res.findings.add(new Finding("exception", p.error, p.mach, p.mach, aDeg, th, 0, 0, 0, p.error));
			return;
		}
		if (!p.finite() || (Double.isNaN(p.xcp) && p.cna != 0)) {
			res.findings.add(new Finding("nonfinite", "output", p.mach, p.mach, aDeg, th, p.cd, p.cna, 0, p.toString()));
		}
		if (p.clamped) {
			res.findings.add(new Finding("clamped", "sanitizer", p.mach, p.mach, aDeg, th, p.cd, p.cn, 0, p.toString()));
		}
		if (!(p.cd > 0)) {
			res.findings.add(new Finding("CD<=0", "CD", p.mach, p.mach, aDeg, th, p.cd, 0, 0, p.toString()));
		}
		if (smallAoa) {
			if (p.cna < 0) {
				res.findings.add(new Finding("sign", "CNa<0", p.mach, p.mach, aDeg, th, p.cna, 0, 0, p.toString()));
			}
			if (p.cna >= 1.0 && Double.isFinite(p.xcp) && (p.xcp < -0.25 * L || p.xcp > 1.25 * L)) {
				res.findings.add(new Finding("CPbounds", "xCP/L", p.mach, p.mach, aDeg, th, p.xcp / L, p.cna, 0,
						p.toString()));
			}
			if (p.cmq > 0) {
				res.findings.add(new Finding("sign", "Cmq>0", p.mach, p.mach, aDeg, th, p.cmq, 0, 0, p.toString()));
			}
		}
	}

	static void attribute(FuzzAeroProbe probe, Finding f, double L) {
		try {
			double a = Math.toRadians(f.aoaDeg), th = Math.toRadians(f.rollDeg);
			Map<String, double[]> A = probe.breakdown(f.machA, a, th);
			Map<String, double[]> B = probe.breakdown(f.machB, a, th);
			int idx;
			switch (f.quantity) {
				case "CNa":
					idx = 4;
					break;
				case "xCP":
					idx = 5;
					break;
				case "Cmq":
					idx = 6;
					break;
				default:
					idx = 0;
			}
			double total = 0, best = -1;
			String bestKey = "";
			for (String key : B.keySet()) {
				double[] va = A.get(key), vb = B.get(key);
				if (va == null) {
					continue;
				}
				double d = Math.abs(vb[idx] - va[idx]);
				if (!Double.isFinite(d)) {
					d = Double.MAX_VALUE;
				}
				total += d;
				if (d > best) {
					best = d;
					bestKey = key;
					if (idx == 0) {
						double dp = Math.abs(vb[1] - va[1]), db = Math.abs(vb[2] - va[2]), df = Math.abs(vb[3] - va[3]);
						f.subpart = (dp >= db && dp >= df) ? "pressure" : (db >= df ? "base" : "friction");
					}
				}
			}
			f.component = bestKey.replaceAll(":.*", "");
			f.share = total > 0 ? best / total : Double.NaN;
			double sumDelta = 0;
			for (String key : B.keySet()) {
				double[] va = A.get(key), vb = B.get(key);
				if (va != null) {
					sumDelta += vb[idx] - va[idx];
				}
			}
			if (idx == 0 && Math.abs(sumDelta) < 0.3 * Math.abs(f.valueB - f.valueA)) {
				f.component = "ROCKET-LEVEL(" + f.component + ")";
			}
		} catch (Throwable t) {
			f.component = "attribution-failed:" + t.getClass().getSimpleName();
		}
	}

	// ------------------------------------------------------------------ rows (ORP campaign format)

	static String findingRow(Result r, Finding f) {
		return CompareEnv.fmt("%d\t%s\t%s\t%.4f\t%.4f\t%.1f\t%.1f\t%.8g\t%.8g\t%.6g\t%s\t%s\t%.3f\t%s\t%s\t%s", r.seed,
				f.check, f.quantity, f.machA, f.machB, f.aoaDeg, f.rollDeg, f.valueA, f.valueB, f.rel, f.kind,
				f.component, f.share, f.subpart, f.detail.replace('\t', ' '), r.features);
	}

	static String rocketRowCore(Result r) {
		return CompareEnv.fmt("%d\t%d\t%.5f\t%.3f\t%.5f\t%.3f\t%.5f\t%.3f\t%.5f\t%.3f\t%s\t%s\t%s", r.evals,
				r.findings.size(), r.worstJump[0], r.worstJumpMach[0], r.worstJump[1], r.worstJumpMach[1],
				r.worstJump[2], r.worstJumpMach[2], r.worstJump[3], r.worstJumpMach[3],
				r.crash == null ? "" : r.crash.replace('\t', ' '), r.features, r.spec);
	}

	// ------------------------------------------------------------------ parallel runner

	static <T> List<T> parallel(int threads, int n, IntFunction<T> task) throws Exception {
		ExecutorService pool = Executors.newFixedThreadPool(threads, r -> {
			Thread t = new Thread(r, "fuzz");
			t.setDaemon(true);
			return t;
		});
		AtomicInteger done = new AtomicInteger();
		long t0 = System.nanoTime();
		int step = Math.max(1, n / 40);
		try {
			List<Future<T>> futures = new ArrayList<>(n);
			for (int i = 0; i < n; i++) {
				final int idx = i;
				futures.add(pool.submit(() -> {
					T r = task.apply(idx);
					int d = done.incrementAndGet();
					if (d % step == 0 || d == n) {
						System.out.println(CompareEnv.fmt("[fuzz %s] %d/%d done, %.0f s elapsed, %d threads",
								Compat.VARIANT, d, n, (System.nanoTime() - t0) * 1e-9, threads));
					}
					return r;
				}));
			}
			List<T> out = new ArrayList<>(n);
			for (Future<T> f : futures) {
				out.add(f.get());
			}
			return out;
		} finally {
			pool.shutdownNow();
		}
	}

	@Test
	void fuzz() throws Exception {
		String nSetting = CompareEnv.setting("fuzzRockets", null);
		assumeTrue(nSetting != null, "set -PcompareFuzzRockets=N to run the fuzz campaign");
		int n = Integer.parseInt(nSetting);
		long base = Long.parseLong(CompareEnv.setting("fuzzSeed", "1000000"));
		int first = Integer.parseInt(CompareEnv.setting("fuzzFirst", "0"));
		int threads = CompareEnv.threads();
		String tag = CompareEnv.setting("fuzzTag", "");
		List<Long> seeds = new ArrayList<>();
		for (int i = first; i < first + n; i++) {
			seeds.add(base + i);
		}
		long t0 = System.nanoTime();
		List<Result> results = parallel(threads, seeds.size(), k -> runRocket(seeds.get(k)));
		double wall = (System.nanoTime() - t0) * 1e-9;
		write(results, wall, threads, tag);
	}

	static void write(List<Result> results, double wall, int threads, String tag) throws Exception {
		String sfx = tag.isEmpty() ? "" : "-" + tag;
		long evals = 0;
		double cpu = 0, evalCpu = 0;
		int crashes = 0, findings = 0, substituted = 0;
		int[][] cont = new int[4][2];
		int[] rocketsWithStep = new int[4], rocketsWithSteep = new int[4];
		int rocketsWithAnyStep = 0;
		Map<String, int[]> other = new TreeMap<>(); // check|quantity -> {points, rockets}
		try (PrintWriter fw = CompareEnv.writer("fuzz-findings" + sfx + ".csv");
				PrintWriter rw = CompareEnv.writer("fuzz-rockets" + sfx + ".csv");
				PrintWriter cw = CompareEnv.writer("fuzz-continuity-raw" + sfx + ".csv")) {
			fw.println("seed\tcheck\tquantity\tmachA\tmachB\taoaDeg\trollDeg\tvalueA\tvalueB\trel\tkind\tcomponent"
					+ "\tshare\tsubpart\tdetail\tfeatures");
			rw.println("seed\tseconds\tevals\tfindings\tjCD\tjCDM\tjCNa\tjCNaM\tjxCP\tjxCPM\tjCmq\tjCmqM\tcrash"
					+ "\tfeatures\tspec\tcpuSeconds\tevalCpuSeconds\tstepCD\tsteepCD\tstepCNa\tsteepCNa\tstepxCP"
					+ "\tsteepxCP\tstepCmq\tsteepCmq\tcounts\tsubstitutions");
			cw.println("seed\tquantity\tkind\tmachA\tmachB\tvalueA\tvalueB\trel\tirregularity");
			for (Result r : results) {
				evals += r.evals;
				cpu += r.cpuSeconds;
				evalCpu += r.evalCpuSeconds;
				if (r.crash != null) {
					crashes++;
				}
				if (!r.substitutions.isEmpty()) {
					substituted++;
				}
				findings += r.findings.size();
				boolean anyStep = false;
				for (int k = 0; k < 4; k++) {
					cont[k][0] += r.continuity[k][0];
					cont[k][1] += r.continuity[k][1];
					if (r.continuity[k][0] > 0) {
						rocketsWithStep[k]++;
						anyStep = true;
					}
					if (r.continuity[k][1] > 0) {
						rocketsWithSteep[k]++;
					}
				}
				if (anyStep) {
					rocketsWithAnyStep++;
				}
				for (Map.Entry<String, Integer> e : r.counts.entrySet()) {
					// exception messages vary; group by check and exception class
					String key = e.getKey().startsWith("exception|") ? "exception|" + e.getKey().substring(10)
							.replaceAll(":.*", "") : e.getKey();
					int[] v = other.computeIfAbsent(key, x -> new int[2]);
					v[0] += e.getValue();
					v[1]++;
				}
				for (Finding f : r.findings) {
					fw.println(findingRow(r, f));
				}
				StringBuilder counts = new StringBuilder();
				for (Map.Entry<String, Integer> e : r.counts.entrySet()) {
					counts.append(counts.length() == 0 ? "" : ";").append(e.getKey().replace('\t', ' ')).append('=')
							.append(e.getValue());
				}
				rw.println(CompareEnv.fmt("%d\t%.2f\t", r.seed, r.seconds) + rocketRowCore(r)
						+ CompareEnv.fmt("\t%.3f\t%.3f\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%s\t%s", r.cpuSeconds,
								r.evalCpuSeconds, r.continuity[0][0], r.continuity[0][1], r.continuity[1][0],
								r.continuity[1][1], r.continuity[2][0], r.continuity[2][1], r.continuity[3][0],
								r.continuity[3][1], counts, r.substitutions));
				for (Finding f : r.rawContinuity) {
					cw.println(CompareEnv.fmt("%d\t%s\t%s\t%.4f\t%.4f\t%.8g\t%.8g\t%.6g\t%s", r.seed, f.quantity, f.kind,
							f.machA, f.machB, f.valueA, f.valueB, f.rel, f.detail.replace("irregularity=", "")));
				}
			}
		}
		try (PrintWriter sw = CompareEnv.writer("fuzz-summary" + sfx + ".txt")) {
			int n = results.size();
			sw.println("program=" + Compat.VARIANT);
			sw.println(CompareEnv.fmt("rockets=%d seeds=%d..%d threads=%d wall=%.0fs", n, results.get(0).seed,
					results.get(n - 1).seed, threads, wall));
			sw.println(CompareEnv.fmt("evals=%d cpu=%.1fs evalCpu=%.1fs cpuPerRocket=%.3fs evalsPerEvalCpuSecond=%.0f",
					evals, cpu, evalCpu, cpu / n, evals / evalCpu));
			sw.println(CompareEnv.fmt("crashes=%d findingRows=%d rocketsWithSubstitution=%d hasCmq=%b hasClampWarning=%b",
					crashes, findings, substituted, FuzzCompat.HAS_CMQ, FuzzCompat.HAS_CLAMP_WARNING));
			for (int k = 0; k < 4; k++) {
				sw.println(CompareEnv.fmt("continuity %-4s STEP=%d (rockets %d) STEEP=%d (rockets %d)", Q[k], cont[k][0],
						rocketsWithStep[k], cont[k][1], rocketsWithSteep[k]));
			}
			sw.println("rocketsWithAnyStep=" + rocketsWithAnyStep);
			for (Map.Entry<String, int[]> e : other.entrySet()) {
				sw.println(CompareEnv.fmt("%s points=%d rockets=%d", e.getKey(), e.getValue()[0], e.getValue()[1]));
			}
		}
		System.out.println(CompareEnv.fmt("fuzz %s: rockets=%d evals=%d crashes=%d findings=%d wall=%.0fs cpu=%.0fs",
				Compat.VARIANT, results.size(), evals, crashes, findings, wall, cpu));
	}
}
