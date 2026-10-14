package info.openrocket.core.util;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.Callable;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.ThreadFactory;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Runs the independent flights (or sweep points) of a heavy test class on all cores of the
 * test JVM, keeping the results, and the {@link TestLog} lines each task writes, in submission
 * order. A parallel run therefore produces the same tables, CSVs and assertions as a
 * sequential one: simulations are deterministic for a fixed random seed and share no mutable
 * state, so only the wall time changes.
 * <p>
 * Gradle forks give parallelism <i>between</i> test classes; this gives it <i>within</i> the
 * few classes that run tens of flights and would otherwise form the tail of the test run.
 * <p>
 * Thread count: system property {@value #THREADS_PROPERTY} (Gradle: {@code -PtestThreads=N},
 * {@code 1} forces sequential execution, e.g. to compare against a parallel run); by default
 * every available processor. Callers whose tasks hold large flight-data arrays pass a
 * per-task memory estimate so the thread count also fits the fork's heap.
 * <p>
 * Tasks submitted from inside a pool thread run inline on that thread, so nested use cannot
 * deadlock the fixed-size pool.
 */
public final class TestParallel {

	/** System property overriding the number of threads (1 = sequential). */
	public static final String THREADS_PROPERTY = "orp.test.threads";

	/** Callable that may throw; lets lambdas over checked-exception APIs be passed directly. */
	@FunctionalInterface
	public interface Task<I, T> {
		T apply(I input) throws Exception;
	}

	private static final ThreadLocal<Boolean> IN_POOL = ThreadLocal.withInitial(() -> false);

	private static ExecutorService pool;
	private static int poolSize;

	private TestParallel() {
	}

	/** @return the configured thread count (at least 1) */
	public static int threads() {
		String prop = System.getProperty(THREADS_PROPERTY);
		if (prop != null && !prop.isBlank()) {
			try {
				return Math.max(1, Integer.parseInt(prop.trim()));
			} catch (NumberFormatException ignored) {
				// fall through to the default
			}
		}
		return Math.max(1, Runtime.getRuntime().availableProcessors());
	}

	/**
	 * @param memoryPerTaskMb rough peak heap one task needs, or 0 if negligible
	 * @return the thread count, limited so that many tasks fit in about 80 % of the max heap
	 */
	public static int threads(int memoryPerTaskMb) {
		int n = threads();
		if (memoryPerTaskMb > 0) {
			long maxMb = Runtime.getRuntime().maxMemory() / (1024L * 1024L);
			n = (int) Math.max(1, Math.min(n, (maxMb * 8 / 10) / memoryPerTaskMb));
		}
		return n;
	}

	/** Apply {@code fn} to every input in parallel; results are in input order. */
	public static <I, T> List<T> map(List<I> inputs, Task<? super I, ? extends T> fn) throws Exception {
		return map(inputs, 0, fn);
	}

	/**
	 * Apply {@code fn} to every input on up to {@link #threads(int)} threads. Results, and
	 * the {@link TestLog} output of each task, come back in input order. If tasks fail, the
	 * failure of the first failing input (in input order) is rethrown after all tasks finish,
	 * as a sequential loop would have thrown it.
	 */
	public static <I, T> List<T> map(List<I> inputs, int memoryPerTaskMb, Task<? super I, ? extends T> fn)
			throws Exception {
		int n = Math.min(threads(memoryPerTaskMb), inputs.size());
		List<T> out = new ArrayList<>(inputs.size());
		if (n <= 1 || IN_POOL.get()) {
			for (I input : inputs) {
				out.add(fn.apply(input));
			}
			return out;
		}
		ExecutorService executor = executor(n);
		// Bound concurrency to n even when the shared pool is larger.
		java.util.concurrent.Semaphore permits = new java.util.concurrent.Semaphore(n);
		List<Future<TestLog.Captured<T>>> futures = new ArrayList<>(inputs.size());
		for (I input : inputs) {
			futures.add(executor.submit(() -> {
				permits.acquire();
				try {
					return TestLog.capture(() -> fn.apply(input));
				} finally {
					permits.release();
				}
			}));
		}
		Exception first = null;
		for (Future<TestLog.Captured<T>> f : futures) {
			try {
				TestLog.Captured<T> c = f.get();
				if (first == null) {
					out.add(c.replay());
				}
			} catch (ExecutionException e) {
				if (first == null) {
					first = unwrap(e);
				}
			}
		}
		if (first != null) {
			throw first;
		}
		return out;
	}

	/** Run independent actions in parallel (e.g. the flights a test method prefetches). */
	public static List<Object> all(List<Callable<?>> tasks) throws Exception {
		return map(tasks, Callable::call);
	}

	/**
	 * Start {@code task} in the background and return its future; {@link TestLog} output is
	 * replayed when {@link #get} is called. Use this to prefetch flights several test methods
	 * of a class will need, so they run concurrently instead of one method after another.
	 */
	public static <T> Future<TestLog.Captured<T>> submit(Callable<T> task) {
		if (threads() <= 1 || IN_POOL.get()) {
			java.util.concurrent.CompletableFuture<TestLog.Captured<T>> done = new java.util.concurrent.CompletableFuture<>();
			try {
				done.complete(new TestLog.Captured<>(task.call(), ""));
			} catch (Exception e) {
				done.completeExceptionally(e);
			}
			return done;
		}
		return executor(threads()).submit(() -> TestLog.capture(task));
	}

	/** Wait for a {@link #submit}ted task, replay its log, and return its value. */
	public static <T> T get(Future<TestLog.Captured<T>> future) throws Exception {
		try {
			return future.get().replay();
		} catch (ExecutionException e) {
			throw unwrap(e);
		}
	}

	/**
	 * Wait for prefetched tasks a test class no longer needs (e.g. because a filter ran only
	 * some of its methods), so none is still running when the next class starts. Call from
	 * {@code @AfterAll}; results and failures are discarded.
	 */
	public static void awaitQuietly(java.util.Collection<? extends Future<?>> futures) {
		for (Future<?> f : futures) {
			if (f == null) {
				continue;
			}
			try {
				f.get();
			} catch (InterruptedException e) {
				Thread.currentThread().interrupt();
				return;
			} catch (ExecutionException | java.util.concurrent.CancellationException ignored) {
				// the test that needed it has reported it already
			}
		}
	}

	private static Exception unwrap(ExecutionException e) {
		Throwable cause = e.getCause();
		if (cause instanceof Exception) {
			return (Exception) cause;
		}
		if (cause instanceof Error) {
			throw (Error) cause;
		}
		return e;
	}

	private static synchronized ExecutorService executor(int minSize) {
		if (pool == null || poolSize < minSize) {
			if (pool != null) {
				pool.shutdown();
			}
			poolSize = Math.max(minSize, threads());
			AtomicInteger count = new AtomicInteger();
			ThreadFactory factory = r -> {
				Thread t = new Thread(() -> {
					IN_POOL.set(true);
					r.run();
				}, "test-parallel-" + count.incrementAndGet());
				t.setDaemon(true);
				return t;
			};
			pool = Executors.newFixedThreadPool(poolSize, factory);
		}
		return pool;
	}
}
