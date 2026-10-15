package info.openrocket.core.compare;

import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Set;
import java.util.prefs.AbstractPreferences;

import info.openrocket.core.material.Material;
import info.openrocket.core.preferences.ApplicationPreferences;
import info.openrocket.core.preset.ComponentPreset;

/**
 * The preferences of a fresh installation: every lookup returns the program's own default for
 * that key (what the desktop application's preference store returns before the user changes
 * anything). Values written during a run are kept in memory only, so nothing reaches the
 * machine's real preference store.
 */
public class DefaultPreferences extends ApplicationPreferences {

	private final Map<String, String> values = new LinkedHashMap<>();
	private final Node root = new Node(null, "");

	@Override
	public boolean getBoolean(String key, boolean defaultValue) {
		String v = values.get(key);
		return v == null ? defaultValue : Boolean.parseBoolean(v);
	}

	@Override
	public void putBoolean(String key, boolean value) {
		values.put(key, Boolean.toString(value));
	}

	@Override
	public int getInt(String key, int defaultValue) {
		String v = values.get(key);
		return v == null ? defaultValue : Integer.parseInt(v);
	}

	@Override
	public void putInt(String key, int value) {
		values.put(key, Integer.toString(value));
	}

	@Override
	public double getDouble(String key, double defaultValue) {
		String v = values.get(key);
		return v == null ? defaultValue : Double.parseDouble(v);
	}

	@Override
	public void putDouble(String key, double value) {
		values.put(key, Double.toString(value));
	}

	@Override
	public String getString(String key, String defaultValue) {
		String v = values.get(key);
		return v == null ? defaultValue : v;
	}

	@Override
	public void putString(String key, String value) {
		values.put(key, value);
	}

	@Override
	public String getString(String directory, String key, String defaultValue) {
		return getString(directory + "/" + key, defaultValue);
	}

	@Override
	public void putString(String directory, String key, String value) {
		putString(directory + "/" + key, value);
	}

	@Override
	public java.util.prefs.Preferences getNode(String nodeName) {
		return root.node(nodeName);
	}

	@Override
	public java.util.prefs.Preferences getPreferences() {
		return root;
	}

	@Override
	public void addUserMaterial(Material m) {
	}

	@Override
	public Set<Material> getUserMaterials() {
		return Collections.emptySet();
	}

	@Override
	public void removeUserMaterial(Material m) {
	}

	@Override
	public void setComponentFavorite(ComponentPreset preset, ComponentPreset.Type type, boolean favorite) {
	}

	@Override
	public Set<String> getComponentFavorites(ComponentPreset.Type type) {
		return Collections.emptySet();
	}

	/** In-memory preference node. */
	private static final class Node extends AbstractPreferences {
		private final Map<String, String> kv = new LinkedHashMap<>();
		private final Map<String, Node> children = new LinkedHashMap<>();

		Node(Node parent, String name) {
			super(parent, name);
		}

		@Override
		protected void putSpi(String key, String value) {
			kv.put(key, value);
		}

		@Override
		protected String getSpi(String key) {
			return kv.get(key);
		}

		@Override
		protected void removeSpi(String key) {
			kv.remove(key);
		}

		@Override
		protected void removeNodeSpi() {
			kv.clear();
			children.clear();
		}

		@Override
		protected String[] keysSpi() {
			return kv.keySet().toArray(new String[0]);
		}

		@Override
		protected String[] childrenNamesSpi() {
			return children.keySet().toArray(new String[0]);
		}

		@Override
		protected AbstractPreferences childSpi(String name) {
			return children.computeIfAbsent(name, n -> new Node(this, n));
		}

		@Override
		protected void syncSpi() {
		}

		@Override
		protected void flushSpi() {
		}
	}
}
