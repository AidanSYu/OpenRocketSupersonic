package info.openrocket.core.util;

import java.util.Locale;
import java.util.concurrent.Callable;

/**
 * Console output for diagnostic tables printed by benchmark and validation tests.
 * <p>
 * Silent by default so ordinary test logs stay readable; enable with {@code -Pverbose} (or
 * {@code -Dorp.test.verbose=true} when running outside Gradle).
 * <p>
 * Output written while {@link #capture} runs on the current thread is buffered instead of
 * printed, so {@link TestParallel} can replay each task's lines in submission order and a
 * parallel run prints the same report as a sequential one.
 */
public final class TestLog {

	public static final String VERBOSE_PROPERTY = "orp.test.verbose";

	private static final boolean VERBOSE = Boolean.getBoolean(VERBOSE_PROPERTY);

	private TestLog() {
	}

	/** Per-thread buffer while a {@link #capture} is active on that thread. */
	private static final ThreadLocal<StringBuilder> BUFFER = new ThreadLocal<>();

	public static boolean verbose() {
		return VERBOSE;
	}

	/** A value together with the log text written while computing it. */
	public static final class Captured<T> {
		public final T value;
		public final String log;

		Captured(T value, String log) {
			this.value = value;
			this.log = log;
		}

		/** Print the captured log (if any) and return the value. */
		public T replay() {
			if (VERBOSE && !log.isEmpty()) {
				print(log);
			}
			return value;
		}
	}

	/**
	 * Run {@code task} with this thread's log output buffered instead of printed.
	 * Nested captures append to the outermost buffer.
	 */
	public static <T> Captured<T> capture(Callable<T> task) throws Exception {
		if (BUFFER.get() != null) {
			return new Captured<>(task.call(), "");
		}
		StringBuilder sb = new StringBuilder();
		BUFFER.set(sb);
		try {
			T value = task.call();
			return new Captured<>(value, sb.toString());
		} finally {
			BUFFER.remove();
		}
	}

	private static void emit(String s) {
		StringBuilder sb = BUFFER.get();
		if (sb != null) {
			sb.append(s);
		} else {
			System.out.print(s);
		}
	}

	public static void println() {
		if (VERBOSE) {
			emit(System.lineSeparator());
		}
	}

	public static void println(Object x) {
		if (VERBOSE) {
			emit(x + System.lineSeparator());
		}
	}

	public static void print(Object x) {
		if (VERBOSE) {
			emit(String.valueOf(x));
		}
	}

	public static void printf(String format, Object... args) {
		if (VERBOSE) {
			emit(String.format(format, args));
		}
	}

	public static void printf(Locale locale, String format, Object... args) {
		if (VERBOSE) {
			emit(String.format(locale, format, args));
		}
	}
}
