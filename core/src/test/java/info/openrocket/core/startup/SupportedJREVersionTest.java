package info.openrocket.core.startup;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * The application runs on Java 17 and on every newer Java release, not on Java 17 alone.
 */
public class SupportedJREVersionTest {

	@Test
	void acceptsJava17AndEveryNewerRelease() {
		for (int feature : new int[] { 17, 18, 21, 22, 23, 24, 25, 30 }) {
			assertTrue(Application.isSupportedJREVersion(feature), "Java " + feature);
		}
	}

	@Test
	void rejectsReleasesOlderThan17() {
		for (int feature : new int[] { 8, 11, 16 }) {
			assertFalse(Application.isSupportedJREVersion(feature), "Java " + feature);
		}
	}

	@Test
	void acceptsTheRuntimeRunningTheTests() {
		assertTrue(Application.isSupportedJREVersion(Runtime.version().feature()));
	}
}
