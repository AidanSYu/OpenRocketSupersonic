package info.openrocket.core.startup;

/**
 * Gives tests outside this package access to {@link OpenRocketCore#reset()}, so a test class
 * that initializes the core can release it (and its loaded databases) when it finishes
 * instead of keeping them alive for every later class in the same test JVM.
 */
public final class OpenRocketCoreTestSupport {

	private OpenRocketCoreTestSupport() {
	}

	public static void reset() {
		OpenRocketCore.reset();
	}
}
