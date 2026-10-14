package info.openrocket.core.campaign;

import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.SplittableRandom;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import info.openrocket.core.rocketcomponent.FlightConfiguration;

/**
 * Campaign 1: geometry fuzzer. Builds CAMPAIGN_ROCKETS random rockets
 * ({@link RandomRocketFactory}, seed CAMPAIGN_SEED + index) and for each one:
 * <ol>
 * <li>sweeps Mach 0.01-10 at alpha = 0 on a 0.002 grid (fine everywhere, so the 3 % continuity
 *     criterion is applied uniformly), recording CD, CNa, xCP and Cmq;</li>
 * <li>sweeps alpha 0-20 deg, 90-180 deg and two negative angles at 13 Mach numbers and
 *     three roll angles;</li>
 * <li>re-evaluates random points on a freshly built rocket with a fresh calculator and
 *     demands bitwise-identical results (determinism / cache-history independence).</li>
 * </ol>
 * Findings go to {@code aerofuzz-findings-<shard>.csv}; one row per rocket to
 * {@code aerofuzz-rockets-<shard>.csv}. Nothing is asserted: this is a search, its output is
 * triaged into {@code CampaignFoundRegressionTest}.
 */
@Tag("campaign")
public class AeroFuzzCampaignTest {

	static final double[] AOA_MACHS = { 0.05, 0.3, 0.8, 0.95, 1.0, 1.05, 1.2, 1.5, 2.0, 3.0, 5.0, 8.0, 10.0 };
	static final double[] ROLLS_DEG = { 0, 30, 45 };
	static final double FINE_STEP = 0.002;
	static final double JUMP = 0.03;

	@BeforeAll
	static void setup() {
		Campaign.installInjector();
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
	}

	static final String[] Q = { "CD", "CNa", "xCP", "Cmq" };

	/**
	 * Smallest |CNa| (per radian) a continuity step is measured against. A rocket whose component
	 * lift slopes nearly cancel (nose against boattail, no fins) has a total CNa near zero, where a
	 * relative step of CNa, and any step of the CP it defines, is meaningless; 0.5 is a quarter of
	 * a nose's slender-body CNa of 2.
	 */
	static final double CNA_FLOOR = 0.5;

	/**
	 * Quantity k as the continuity check compares it: the CP enters as the pitching-moment slope
	 * CNa xCP / L, which stays continuous where the CP itself is singular (total CNa through zero).
	 */
	static double qc(AeroProbe.Sample s, int k, double L) {
		return k == 2 ? s.cna * s.xcp / L : q(s, k);
	}

	/**
	 * Step scale of quantity k between two samples: CNa and the moment slope against the larger
	 * |CNa| (at least {@link #CNA_FLOOR}), so a 3 % step of the moment slope is a CP shift of 3 % of
	 * the rocket length on a rocket of normal CNa; CD and Cmq against their own magnitude.
	 */
	static double continuityScale(AeroProbe.Sample s0, AeroProbe.Sample s1, int k, double a, double c) {
		if (k == 1 || k == 2) {
			return Math.max(CNA_FLOOR, Math.max(Math.abs(s0.cna), Math.abs(s1.cna)));
		}
		return Math.max(Math.abs(a), Math.abs(c));
	}

	static double q(AeroProbe.Sample s, int k) {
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

	static Result runRocket(long seed) {
		Result res = new Result();
		res.seed = seed;
		long t0 = System.nanoTime();
		try {
			RandomRocketFactory.Built b = RandomRocketFactory.build(seed);
			res.features = String.join(" ", b.features);
			res.spec = b.spec;
			FlightConfiguration cfg = b.rocket.getSelectedConfiguration();
			AeroProbe probe = new AeroProbe(cfg);
			double L = Math.max(b.length, 1e-6);

			// ---------------------------------------------------------------- 1. fine Mach sweep
			double[] machs = fineMachGrid();
			AeroProbe.Sample[] s = new AeroProbe.Sample[machs.length];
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
					// Below M 0.05 one 0.002 step is a >4 % change in Reynolds number, so the
					// physical Re-dependence of skin friction alone exceeds 3 %; there only an
					// isolated step counts.
					boolean lowMach = machs[i - 1] < 0.05;
					if (rel > JUMP) {
						// isolated step vs steep-but-smooth: compare with neighbouring steps
						double prev = (i >= 2) ? qc(s[i - 1], k, L) - qc(s[i - 2], k, L) : Double.NaN;
						double next = (i + 1 < machs.length) ? qc(s[i + 1], k, L) - qc(s[i], k, L) : Double.NaN;
						double neighbours = Double.isNaN(prev) ? next : Double.isNaN(next) ? prev : 0.5 * (prev + next);
						double irregular = Math.abs((c - a) - neighbours) / scale;
						Finding f = new Finding("continuity", Q[k], machs[i - 1], machs[i], 0, 0, a, c, rel,
								Campaign.fmt("irregularity=%.4f", irregular));
						f.kind = irregular > 0.5 * rel ? "STEP" : "STEEP";
						if (!lowMach || irregular > JUMP) {
							res.findings.add(f);
						}
					}
				}
			}
			// Mach-monotonic sanity: supersonic CNa should not grow from M2 to M10.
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
						AeroProbe.Sample p = probe.eval(m, Math.toRadians(aDeg), Math.toRadians(rollDeg));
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
			RandomRocketFactory.Built b2 = RandomRocketFactory.build(seed);
			for (int k = 0; k < 12; k++) {
				double m = (k < 6) ? machs[r.nextInt(machs.length)] : AOA_MACHS[r.nextInt(AOA_MACHS.length)];
				double aDeg = (k < 6) ? 0 : r.nextInt(21);
				double th = (k < 6) ? 0 : ROLLS_DEG[r.nextInt(3)];
				AeroProbe.Sample inSweep;
				if (k < 6) {
					inSweep = s[index(machs, m)];
				} else {
					inSweep = probe.eval(m, Math.toRadians(aDeg), Math.toRadians(th));
				}
				AeroProbe fresh = new AeroProbe(b2.rocket.getSelectedConfiguration());
				AeroProbe.Sample once = fresh.eval(m, Math.toRadians(aDeg), Math.toRadians(th));
				AeroProbe.Sample twice = fresh.eval(m, Math.toRadians(aDeg), Math.toRadians(th));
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
		return res;
	}

	/**
	 * Keep at most 12 continuity findings per quantity (largest first); collapse every other
	 * (check, quantity) group to its first instance annotated with count and Mach/alpha range.
	 */
	static List<Finding> compress(List<Finding> in) {
		Map<String, List<Finding>> groups = new java.util.LinkedHashMap<>();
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
					first.valueA, first.valueB, first.rel, Campaign.fmt("count=%d M[%.3f,%.3f] a[%.0f,%.0f] first: %s",
							g.size(), mlo, mhi, alo, ahi, first.detail));
			c.kind = first.kind;
			out.add(c);
		}
		return out;
	}

	static double relDiff(AeroProbe.Sample a, AeroProbe.Sample b) {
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

	static void checkPoint(Result res, AeroProbe.Sample p, double L, boolean smallAoa) {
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

	/** Find which component's coefficient moves the most across the flagged pair. */
	static void attribute(AeroProbe probe, Finding f, double L) {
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
			// If components do not explain the total jump, it is a rocket-level term.
			if (idx == 0 && Math.abs(sumDelta) < 0.3 * Math.abs(f.valueB - f.valueA)) {
				f.component = "ROCKET-LEVEL(" + f.component + ")";
			}
		} catch (Throwable t) {
			f.component = "attribution-failed:" + t.getClass().getSimpleName();
		}
	}

	@Test
	void geometryFuzz() throws Exception {
		Campaign.requireEnabled();
		int n = Campaign.envInt("CAMPAIGN_ROCKETS", 2000);
		long base = Campaign.envLong("CAMPAIGN_SEED", 1_000_000L);
		List<Long> seeds = new ArrayList<>();
		for (int i = 0; i < n; i++) {
			if (Campaign.inShard(i)) {
				seeds.add(base + i);
			}
		}
		long t0 = System.nanoTime();
		List<Result> results = Campaign.parallel("aerofuzz", seeds.size(), k -> runRocket(seeds.get(k)));
		double wall = (System.nanoTime() - t0) * 1e-9;

		String tag = Campaign.shardTag();
		long evals = 0;
		int crashes = 0, findings = 0;
		try (PrintWriter fw = Campaign.writer("aerofuzz-findings-" + tag + ".csv");
				PrintWriter rw = Campaign.writer("aerofuzz-rockets-" + tag + ".csv")) {
			fw.println("seed\tcheck\tquantity\tmachA\tmachB\taoaDeg\trollDeg\tvalueA\tvalueB\trel\tkind\tcomponent"
					+ "\tshare\tsubpart\tdetail\tfeatures");
			rw.println("seed\tseconds\tevals\tfindings\tjCD\tjCDM\tjCNa\tjCNaM\tjxCP\tjxCPM\tjCmq\tjCmqM\tcrash"
					+ "\tfeatures\tspec");
			for (Result r : results) {
				evals += r.evals;
				if (r.crash != null) {
					crashes++;
				}
				findings += r.findings.size();
				for (Finding f : r.findings) {
					fw.println(Campaign.fmt("%d\t%s\t%s\t%.4f\t%.4f\t%.1f\t%.1f\t%.8g\t%.8g\t%.6g\t%s\t%s\t%.3f\t%s\t%s\t%s",
							r.seed, f.check, f.quantity, f.machA, f.machB, f.aoaDeg, f.rollDeg, f.valueA, f.valueB,
							f.rel, f.kind, f.component, f.share, f.subpart, f.detail.replace('\t', ' '), r.features));
				}
				rw.println(Campaign.fmt("%d\t%.2f\t%d\t%d\t%.5f\t%.3f\t%.5f\t%.3f\t%.5f\t%.3f\t%.5f\t%.3f\t%s\t%s\t%s",
						r.seed, r.seconds, r.evals, r.findings.size(), r.worstJump[0], r.worstJumpMach[0],
						r.worstJump[1], r.worstJumpMach[1], r.worstJump[2], r.worstJumpMach[2], r.worstJump[3],
						r.worstJumpMach[3], r.crash == null ? "" : r.crash.replace('\t', ' '), r.features, r.spec));
			}
		}
		try (PrintWriter sw = Campaign.writer("aerofuzz-summary-" + tag + ".txt")) {
			sw.println(Campaign.fmt("rockets=%d evals=%d crashes=%d findings=%d wall=%.0fs taskCpu=%.0fs threads=%d",
					results.size(), evals, crashes, findings, wall, Campaign.taskCpuSeconds(), Campaign.threads()));
		}
		System.out.println(Campaign.fmt("aerofuzz %s: rockets=%d evals=%d crashes=%d findings=%d wall=%.0fs cpu=%.0fs",
				tag, results.size(), evals, crashes, findings, wall, Campaign.taskCpuSeconds()));
	}
}
