package info.openrocket.core.campaign;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.io.File;
import java.io.IOException;
import java.io.PrintWriter;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.IntFunction;

import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.startup.Application;

/**
 * Shared plumbing for the long-running verification campaigns in this package.
 * <p>
 * Campaign tests are tagged {@code campaign} and additionally guarded by the
 * {@code ORP_CAMPAIGN} environment variable, so they are skipped (not failed) in every
 * normal test tier without any build.gradle change. Gradle forwards its environment to the
 * test JVMs, so a campaign is run with e.g.
 *
 * <pre>
 * ORP_CAMPAIGN=1 CAMPAIGN_SHARD=0/2 CAMPAIGN_THREADS=20 ./gradlew :core:test --rerun \
 *     --tests info.openrocket.core.campaign.AeroFuzzCampaignTest
 * </pre>
 *
 * Every campaign writes its tables under {@code core/build/test-output/campaign/}. All
 * randomness is seeded, so a shard run is bit-for-bit reproducible.
 * <p>
 * This class deliberately uses only APIs that also exist on upstream OpenRocket
 * {@code unstable}, so the flight campaign can be compiled there for the A/B comparison.
 */
public final class Campaign {

	private Campaign() {
	}

	/** Skip the calling test unless ORP_CAMPAIGN is set. */
	public static void requireEnabled() {
		String v = System.getenv("ORP_CAMPAIGN");
		assumeTrue(v != null && !v.isEmpty() && !"0".equals(v),
				"campaign tests run only with ORP_CAMPAIGN=1 (see Campaign javadoc)");
	}

	public static void installInjector() {
		Module applicationModule = new ServicesForTesting();
		Module pluginModule = new PluginModule();
		Injector injector = Guice.createInjector(applicationModule, pluginModule);
		Application.setInjector(injector);
	}

	public static String env(String name, String def) {
		String v = System.getenv(name);
		return (v == null || v.isEmpty()) ? def : v;
	}

	public static int envInt(String name, int def) {
		return Integer.parseInt(env(name, Integer.toString(def)));
	}

	public static long envLong(String name, long def) {
		return Long.parseLong(env(name, Long.toString(def)));
	}

	/**
	 * CAMPAIGN_SHARD=i/n, or a list of shard indices i,j,k/n so one machine can take a
	 * larger share (default 0/1).
	 */
	public static int[] shardIndices() {
		String[] p = env("CAMPAIGN_SHARD", "0/1").split("/");
		String[] idx = p[0].split(",");
		int[] out = new int[idx.length];
		for (int i = 0; i < idx.length; i++) {
			out[i] = Integer.parseInt(idx[i].trim());
		}
		return out;
	}

	public static int shardCount() {
		return Integer.parseInt(env("CAMPAIGN_SHARD", "0/1").split("/")[1].trim());
	}

	public static String shardTag() {
		return env("CAMPAIGN_SHARD", "0/1").replace("/", "of").replace(",", "-");
	}

	public static boolean inShard(int index) {
		int m = Math.floorMod(index, shardCount());
		for (int s : shardIndices()) {
			if (s == m) {
				return true;
			}
		}
		return false;
	}

	public static int threads() {
		int def = Math.max(1, Runtime.getRuntime().availableProcessors() - 4);
		return Math.max(1, envInt("CAMPAIGN_THREADS", def));
	}

	/** Repository root: nearest ancestor of user.dir that holds settings.gradle. */
	public static Path repoRoot() {
		Path p = Paths.get(System.getProperty("user.dir")).toAbsolutePath();
		for (Path c = p; c != null; c = c.getParent()) {
			if (Files.isRegularFile(c.resolve("settings.gradle"))) {
				return c;
			}
		}
		return p;
	}

	/**
	 * Directory that contains the external validation corpus ({@code simvreal/}), or null. Same
	 * search order as TestRepo#validationDataRoot (ORP_VALIDATION_DATA property or environment
	 * variable, the repository root, then a sibling {@code openrocket-plus-private} checkout);
	 * repeated here so this harness keeps compiling against upstream, which has no TestRepo.
	 */
	public static Path validationDataRoot() {
		String configured = System.getProperty("ORP_VALIDATION_DATA");
		if (configured == null || configured.isBlank()) {
			configured = System.getenv("ORP_VALIDATION_DATA");
		}
		if (configured != null && !configured.isBlank()) {
			Path p = Paths.get(configured.trim()).toAbsolutePath().normalize();
			return Files.isDirectory(p.resolve("simvreal")) ? p : null;
		}
		Path root = repoRoot();
		if (Files.isDirectory(root.resolve("simvreal"))) {
			return root;
		}
		Path sibling = root.getParent() == null ? null : root.getParent().resolve("openrocket-plus-private");
		return sibling != null && Files.isDirectory(sibling.resolve("simvreal")) ? sibling : null;
	}

	/** A repository-relative path, with {@code simvreal/...} resolved in the validation corpus. */
	public static File repoFile(String relative) {
		if (relative.startsWith("simvreal")) {
			Path data = validationDataRoot();
			if (data != null) {
				return data.resolve(relative).toFile();
			}
		}
		return repoRoot().resolve(relative).toFile();
	}

	public static File outDir() {
		File d = repoRoot().resolve("core/build/test-output/campaign").toFile();
		d.mkdirs();
		return d;
	}

	public static PrintWriter writer(String fileName) {
		try {
			return new PrintWriter(Files.newBufferedWriter(new File(outDir(), fileName).toPath(),
					StandardCharsets.UTF_8));
		} catch (IOException e) {
			throw new UncheckedIOException(e);
		}
	}

	public static String fmt(String f, Object... a) {
		return String.format(Locale.US, f, a);
	}

	/**
	 * Run {@code task(i)} for every i in [0, n) on a fixed pool, preserving result order.
	 * Progress is logged to stdout every ~5% of items.
	 */
	public static <T> List<T> parallel(String label, int n, IntFunction<T> task) {
		int threads = threads();
		ExecutorService pool = Executors.newFixedThreadPool(threads, r -> {
			Thread t = new Thread(r, "campaign-" + label);
			t.setDaemon(true);
			return t;
		});
		AtomicInteger done = new AtomicInteger();
		long t0 = System.nanoTime();
		int step = Math.max(1, n / 20);
		try {
			List<Future<T>> futures = new ArrayList<>(n);
			for (int i = 0; i < n; i++) {
				final int idx = i;
				futures.add(pool.submit(() -> {
					long c0 = threadCpuNanos();
					T r;
					try {
						r = task.apply(idx);
					} finally {
						TASK_CPU_NANOS.addAndGet(threadCpuNanos() - c0);
					}
					int d = done.incrementAndGet();
					if (d % step == 0 || d == n) {
						System.out.println(fmt("[%s] %d/%d done, %.0f s elapsed, %d threads", label, d, n,
								(System.nanoTime() - t0) * 1e-9, threads));
					}
					return r;
				}));
			}
			List<T> out = new ArrayList<>(n);
			for (Future<T> f : futures) {
				out.add(f.get());
			}
			return out;
		} catch (Exception e) {
			throw new RuntimeException(e);
		} finally {
			pool.shutdownNow();
		}
	}

	private static final java.util.concurrent.atomic.AtomicLong TASK_CPU_NANOS = new java.util.concurrent.atomic.AtomicLong();

	/** CPU seconds consumed by all tasks run through {@link #parallel} in this JVM. */
	public static double taskCpuSeconds() {
		return TASK_CPU_NANOS.get() * 1e-9;
	}

	/** Account CPU spent on a helper thread (e.g. a simulation run with a watchdog). */
	public static void addCpuNanos(long nanos) {
		TASK_CPU_NANOS.addAndGet(nanos);
	}

	static long threadCpuNanos() {
		java.lang.management.ThreadMXBean b = java.lang.management.ManagementFactory.getThreadMXBean();
		return b.isCurrentThreadCpuTimeSupported() ? b.getCurrentThreadCpuTime() : 0L;
	}
}
