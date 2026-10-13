package info.openrocket.core.util;

import java.util.Locale;

/**
 * Console output for diagnostic tables printed by benchmark and validation tests.
 * <p>
 * Silent by default so ordinary test logs stay readable; enable with {@code -Pverbose} (or
 * {@code -Dorp.test.verbose=true} when running outside Gradle).
 */
public final class TestLog {

	public static final String VERBOSE_PROPERTY = "orp.test.verbose";

	private static final boolean VERBOSE = Boolean.getBoolean(VERBOSE_PROPERTY);

	private TestLog() {
	}

	public static boolean verbose() {
		return VERBOSE;
	}

	public static void println() {
		if (VERBOSE) {
			System.out.println();
		}
	}

	public static void println(Object x) {
		if (VERBOSE) {
			System.out.println(x);
		}
	}

	public static void print(Object x) {
		if (VERBOSE) {
			System.out.print(x);
		}
	}

	public static void printf(String format, Object... args) {
		if (VERBOSE) {
			System.out.printf(format, args);
		}
	}

	public static void printf(Locale locale, String format, Object... args) {
		if (VERBOSE) {
			System.out.printf(locale, format, args);
		}
	}
}
