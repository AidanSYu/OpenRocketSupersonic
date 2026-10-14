package info.openrocket.swing.util;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.prefs.AbstractPreferences;

/**
 * A {@link java.util.prefs.Preferences} tree held in memory only, for tests.
 * <p>
 * The platform user-preference store is one file per user (on macOS a single plist) that every
 * JVM syncs from disk periodically; with parallel test forks one JVM's sync could drop another's
 * freshly written node, so a test that wrote a preference and read it back failed at random. An
 * in-memory tree has no shared store, and tests no longer write into the developer's own
 * preferences.
 */
public final class InMemoryPreferences extends AbstractPreferences {

	private final Map<String, String> values = new LinkedHashMap<>();
	private final Map<String, InMemoryPreferences> children = new LinkedHashMap<>();

	/** A new, empty root. */
	public InMemoryPreferences() {
		this(null, "");
	}

	private InMemoryPreferences(InMemoryPreferences parent, String name) {
		super(parent, name);
	}

	@Override
	protected void putSpi(String key, String value) {
		values.put(key, value);
	}

	@Override
	protected String getSpi(String key) {
		return values.get(key);
	}

	@Override
	protected void removeSpi(String key) {
		values.remove(key);
	}

	@Override
	protected void removeNodeSpi() {
		values.clear();
		children.clear();
	}

	@Override
	protected String[] keysSpi() {
		return values.keySet().toArray(new String[0]);
	}

	@Override
	protected String[] childrenNamesSpi() {
		return children.keySet().toArray(new String[0]);
	}

	@Override
	protected AbstractPreferences childSpi(String name) {
		return children.computeIfAbsent(name, n -> new InMemoryPreferences(this, n));
	}

	@Override
	protected void syncSpi() {
		// nothing persisted
	}

	@Override
	protected void flushSpi() {
		// nothing persisted
	}
}
