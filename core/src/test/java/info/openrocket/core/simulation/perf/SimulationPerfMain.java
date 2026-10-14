package info.openrocket.core.simulation.perf;

import java.io.BufferedOutputStream;
import java.io.DataInputStream;
import java.io.DataOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.PrintStream;
import java.lang.management.ManagementFactory;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicLong;

import info.openrocket.core.aerodynamics.AerodynamicCalculator;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.models.atmosphere.AtmosphericConditions;
import info.openrocket.core.rocketcomponent.FlightConfiguration;

/**
 * Simulation performance harness (run as a plain Java main on the test runtime classpath; it is
 * not a test). Commands:
 * <pre>
 *   golden  OUT_FILE [DUMP_DIR] [THREADS]   fingerprint every corpus flight (see {@link PerfCorpus})
 *   compare DUMP_DIR_A DUMP_DIR_B            max relative difference of every recorded series
 *   flight  CASE_ID WARMUP ITERS             wall time of single flights (warm median)
 *   aero    CASE_ID ITERS                    ns and bytes per getAerodynamicForces call (warm median)
 *   throughput THREADS SECONDS CASE_ID...    sims/s with THREADS concurrent simulations
 *   suite   [THREADS]                        the standard benchmark table
 *   loop    SECONDS CASE_ID...               fly the cases repeatedly (for profiling)
 *   list                                     list the corpus case ids
 * </pre>
 */
public final class SimulationPerfMain {

	/** The standard benchmark flights: subsonic HPR, supersonic, two-stage, hypersonic, pods. */
	public static final String[] SUITE = {
			"simvreal/Raven.CDX1",
			"simvreal/Qu8k.CDX1",
			"simvreal/MESOS 293K Flight.CDX1",
			"sounding/nike_apache_1965_14_75_gr.ork",
			"example/Pods--powered with recovery deployment.ork#0",
	};

	private static final Object THREAD_BEAN = ManagementFactory.getThreadMXBean();
	private static final java.lang.reflect.Method ALLOCATED_BYTES;

	static {
		java.lang.reflect.Method m = null;
		try {
			m = Class.forName("com.sun.management.ThreadMXBean").getMethod("getThreadAllocatedBytes", long.class);
		} catch (ReflectiveOperationException e) {
			// allocation figures read 0
		}
		ALLOCATED_BYTES = m;
	}

	/** @return bytes allocated so far by the thread (com.sun.management, read reflectively) */
	static long allocatedBytes(long tid) {
		try {
			return ALLOCATED_BYTES == null ? 0 : (Long) ALLOCATED_BYTES.invoke(THREAD_BEAN, tid);
		} catch (ReflectiveOperationException e) {
			return 0;
		}
	}

	private SimulationPerfMain() {
	}

	public static void main(String[] args) throws Exception {
		Locale.setDefault(Locale.US);
		PerfCorpus.init();
		PrintStream out = System.out;
		switch (args[0]) {
			case "list" -> {
				for (PerfCorpus.FlightCase c : PerfCorpus.allCases()) {
					out.println(c.id);
				}
			}
			case "golden" -> golden(Path.of(args[1]), args.length > 2 && !args[2].equals("-") ? Path.of(args[2]) : null,
					args.length > 3 ? Integer.parseInt(args[3]) : Runtime.getRuntime().availableProcessors());
			case "compare" -> compare(Path.of(args[1]), Path.of(args[2]));
			case "flight" -> out.println(flight(args[1], Integer.parseInt(args[2]), Integer.parseInt(args[3])));
			case "aero" -> out.println(aero(args[1], Integer.parseInt(args[2])));
			case "throughput" -> out.println(throughput(Integer.parseInt(args[1]), Double.parseDouble(args[2]),
					Arrays.copyOfRange(args, 3, args.length)));
			case "suite" -> suite(args.length > 1 ? Integer.parseInt(args[1]) : Runtime.getRuntime().availableProcessors());
			case "loop" -> loop(Double.parseDouble(args[1]), Arrays.copyOfRange(args, 2, args.length));
			default -> throw new IllegalArgumentException("unknown command " + args[0]);
		}
		System.exit(0);
	}

	// ---------------------------------------------------------------- golden / compare

	/** Fly every corpus case (in parallel) and write one fingerprint line per case, in case order. */
	static void golden(Path outFile, Path dumpDir, int threads) throws Exception {
		List<String> lines = goldenLines(dumpDir, threads);
		Files.write(outFile, lines, StandardCharsets.UTF_8);
		System.out.println("wrote " + lines.size() + " fingerprints to " + outFile);
	}

	public static List<String> goldenLines(Path dumpDir, int threads) throws Exception {
		List<PerfCorpus.FlightCase> cases = PerfCorpus.allCases();
		if (dumpDir != null) {
			Files.createDirectories(dumpDir);
		}
		ExecutorService pool = Executors.newFixedThreadPool(threads);
		try {
			// Longest first so the pool's tail is short
			List<Future<String>> futures = new ArrayList<>();
			for (PerfCorpus.FlightCase c : cases) {
				futures.add(pool.submit(() -> {
					long t0 = System.nanoTime();
					PerfCorpus.Prepared p = c.prepare();
					Throwable ended = p.fly();
					String fp = PerfCorpus.fingerprint(p, ended);
					if (dumpDir != null) {
						Path f = dumpDir.resolve(c.id.replaceAll("[^A-Za-z0-9._#-]", "_") + ".bin");
						try (DataOutputStream o = new DataOutputStream(new BufferedOutputStream(Files.newOutputStream(f)))) {
							PerfCorpus.dump(p, o);
						}
					}
					System.err.printf(Locale.US, "%8.1f s  %s%n", (System.nanoTime() - t0) / 1e9, c.id);
					return fp;
				}));
			}
			List<String> lines = new ArrayList<>();
			for (Future<String> f : futures) {
				lines.add(f.get());
			}
			return lines;
		} finally {
			pool.shutdownNow();
		}
	}

	/** Report, per case, the largest relative difference over every recorded value. */
	static void compare(Path a, Path b) throws IOException {
		File[] files = a.toFile().listFiles((d, n) -> n.endsWith(".bin"));
		Arrays.sort(files);
		double worst = 0;
		for (File fa : files) {
			File fb = b.resolve(fa.getName()).toFile();
			if (!fb.exists()) {
				System.out.println("MISSING " + fa.getName());
				continue;
			}
			Map<String, double[]> sa = readDump(fa);
			Map<String, double[]> sb = readDump(fb);
			double caseWorst = 0;
			String worstKey = "";
			int identical = 0;
			for (Map.Entry<String, double[]> e : sa.entrySet()) {
				double[] va = e.getValue();
				double[] vb = sb.get(e.getKey());
				if (vb == null || vb.length != va.length) {
					System.out.println(fa.getName() + " SHAPE " + e.getKey() + " " + va.length + " vs "
							+ (vb == null ? "missing" : vb.length));
					caseWorst = Double.POSITIVE_INFINITY;
					continue;
				}
				boolean same = true;
				for (int i = 0; i < va.length; i++) {
					if (Double.doubleToLongBits(va[i]) == Double.doubleToLongBits(vb[i])) {
						continue;
					}
					same = false;
					double scale = Math.max(Math.abs(va[i]), Math.abs(vb[i]));
					double rel = Double.isNaN(va[i]) || Double.isNaN(vb[i]) ? Double.POSITIVE_INFINITY
							: Math.abs(va[i] - vb[i]) / scale;
					if (rel > caseWorst) {
						caseWorst = rel;
						worstKey = e.getKey() + "[" + i + "]";
					}
				}
				if (same) {
					identical++;
				}
			}
			if (sb.size() != sa.size()) {
				System.out.println(fa.getName() + " series count " + sa.size() + " vs " + sb.size());
			}
			System.out.printf(Locale.US, "%-70s %4d/%4d identical  max rel %.3g %s%n", fa.getName(), identical,
					sa.size(), caseWorst, worstKey);
			worst = Math.max(worst, caseWorst);
		}
		System.out.printf(Locale.US, "WORST max relative difference: %.3g%n", worst);
	}

	private static Map<String, double[]> readDump(File f) throws IOException {
		Map<String, double[]> m = new HashMap<>();
		try (DataInputStream in = new DataInputStream(new java.io.BufferedInputStream(new FileInputStream(f)))) {
			int branches = in.readInt();
			for (int b = 0; b < branches; b++) {
				String bn = b + ":" + in.readUTF();
				int types = in.readInt();
				for (int t = 0; t < types; t++) {
					String key = bn + "/" + in.readUTF();
					double[] v = new double[in.readInt()];
					for (int i = 0; i < v.length; i++) {
						v[i] = in.readDouble();
					}
					m.put(key, v);
				}
			}
		}
		return m;
	}

	// ---------------------------------------------------------------- benchmarks

	/** Result of a timed benchmark: per-iteration samples. */
	public record Samples(String what, double[] values, String unit, double bytesPerIter) {
		double median() {
			double[] s = values.clone();
			Arrays.sort(s);
			return s.length % 2 == 1 ? s[s.length / 2] : 0.5 * (s[s.length / 2 - 1] + s[s.length / 2]);
		}

		double min() {
			return Arrays.stream(values).min().orElse(Double.NaN);
		}

		@Override
		public String toString() {
			// for aero, bytesPerIter is bytes per call * 1e6 so the same "MB" column reads bytes/call
			return String.format(Locale.US, "%-58s median %10.3f %-7s (min %.3f, n=%d)  %.2f MB/iter", what, median(),
					unit, min(), values.length, bytesPerIter / 1e6);
		}
	}

	/** Time single flights after WARMUP untimed ones; loading the document is not timed. */
	public static Samples flight(String caseId, int warmup, int iters) throws Exception {
		PerfCorpus.FlightCase c = PerfCorpus.find(caseId);
		long tid = Thread.currentThread().getId();
		for (int i = 0; i < warmup; i++) {
			c.prepare().fly();
		}
		double[] ms = new double[iters];
		long bytes = 0;
		for (int i = 0; i < iters; i++) {
			PerfCorpus.Prepared p = c.prepare();
			long b0 = allocatedBytes(tid);
			long t0 = System.nanoTime();
			p.fly();
			ms[i] = (System.nanoTime() - t0) / 1e6;
			bytes += allocatedBytes(tid) - b0;
		}
		return new Samples("flight " + caseId, ms, "ms", (double) bytes / iters);
	}

	/**
	 * Time getAerodynamicForces over a grid of Mach numbers and angles of attack, on the case's
	 * rocket. Each sample is the mean over one pass of the grid repeated 50 times.
	 */
	public static Samples aero(String caseId, int iters) throws Exception {
		PerfCorpus.Prepared p = PerfCorpus.find(caseId).prepare();
		FlightConfiguration config = p.simulation.getActiveConfiguration();
		AerodynamicCalculator calc = new BarrowmanCalculator();
		double[] machs = { 0.3, 0.8, 0.98, 1.3, 2.0, 3.5, 5.0 };
		double[] aoas = { 0.0, Math.toRadians(2), Math.toRadians(6) };
		List<FlightConditions> grid = new ArrayList<>();
		for (double m : machs) {
			for (double a : aoas) {
				FlightConditions fc = new FlightConditions(config);
				fc.setAtmosphericConditions(new AtmosphericConditions(260, 60000));
				fc.setMach(m);
				fc.setAOA(a);
				fc.setTheta(0.3);
				fc.setRollRate(2.0);
				fc.setPitchRate(0.1);
				fc.setThrustLevel(m < 2 ? 1.0 : 0.0);
				grid.add(fc);
			}
		}
		WarningSet warnings = new WarningSet();
		int reps = 50;
		long tid = Thread.currentThread().getId();
		double sink = 0;
		// warm-up
		for (int i = 0; i < 400; i++) {
			for (FlightConditions fc : grid) {
				sink += calc.getAerodynamicForces(config, fc, warnings).getCD();
			}
		}
		double[] ns = new double[iters];
		long bytes = 0;
		long calls = 0;
		for (int i = 0; i < iters; i++) {
			long b0 = allocatedBytes(tid);
			long t0 = System.nanoTime();
			for (int r = 0; r < reps; r++) {
				for (FlightConditions fc : grid) {
					sink += calc.getAerodynamicForces(config, fc, warnings).getCD();
				}
			}
			ns[i] = (double) (System.nanoTime() - t0) / (reps * grid.size());
			bytes += allocatedBytes(tid) - b0;
			calls += (long) reps * grid.size();
		}
		if (sink == 42) {
			System.out.println();
		}
		return new Samples("aero " + caseId, ns, "ns/call", (double) bytes / calls * 1e6);
	}

	/**
	 * Run THREADS simulations at a time for SECONDS (after a warm-up of the same length), each
	 * thread cycling through the cases, and report completed sims/s.
	 */
	public static double throughput(int threads, double seconds, String... caseIds) throws Exception {
		List<PerfCorpus.FlightCase> cases = new ArrayList<>();
		for (String id : caseIds) {
			cases.add(PerfCorpus.find(id));
		}
		runFor(threads, seconds, cases); // warm-up
		long done = runFor(threads, seconds, cases);
		return done / seconds;
	}

	private static long runFor(int threads, double seconds, List<PerfCorpus.FlightCase> cases) throws Exception {
		ExecutorService pool = Executors.newFixedThreadPool(threads);
		AtomicBoolean stop = new AtomicBoolean(false);
		AtomicLong done = new AtomicLong();
		List<Future<?>> fs = new ArrayList<>();
		for (int t = 0; t < threads; t++) {
			final int offset = t;
			fs.add(pool.submit(() -> {
				int i = offset;
				while (!stop.get()) {
					PerfCorpus.Prepared p;
					try {
						p = cases.get(i++ % cases.size()).prepare();
					} catch (Exception e) {
						throw new RuntimeException(e);
					}
					p.fly();
					if (!stop.get()) {
						done.incrementAndGet();
					}
				}
				return null;
			}));
		}
		Thread.sleep((long) (seconds * 1000));
		stop.set(true);
		long n = done.get();
		for (Future<?> f : fs) {
			f.get();
		}
		pool.shutdown();
		return n;
	}

	static void suite(int threads) throws Exception {
		PrintStream out = System.out;
		out.println("== single flights (warm median, document load not timed) ==");
		for (String id : SUITE) {
			int iters = id.contains("MESOS") ? 5 : 9;
			out.println(flight(id, id.contains("MESOS") ? 2 : 5, iters));
		}
		out.println("== aero calls ==");
		for (String id : SUITE) {
			out.println(aero(id, 15));
		}
		out.println("== throughput ==");
		String[] mix = { "simvreal/Raven.CDX1", "simvreal/Qu8k.CDX1", "sounding/nike_apache_1965_14_75_gr.ork",
				"example/Pods--powered with recovery deployment.ork#0" };
		double one = throughput(1, 20, mix);
		out.printf(Locale.US, "throughput  1 thread : %.3f sims/s%n", one);
		double many = throughput(threads, 20, mix);
		out.printf(Locale.US, "throughput %2d threads: %.3f sims/s  (scaling %.2fx of %d ideal)%n", threads, many,
				many / one, threads);
	}

	static void loop(double seconds, String... caseIds) throws Exception {
		List<PerfCorpus.FlightCase> cases = new ArrayList<>();
		for (String id : caseIds) {
			cases.add(PerfCorpus.find(id));
		}
		long end = System.nanoTime() + (long) (seconds * 1e9);
		int n = 0;
		while (System.nanoTime() < end) {
			cases.get(n++ % cases.size()).prepare().fly();
		}
		System.out.println("flew " + n + " flights");
	}
}
