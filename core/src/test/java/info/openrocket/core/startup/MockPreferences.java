package info.openrocket.core.startup;

import java.util.Set;

import com.google.inject.Singleton;
import info.openrocket.core.material.Material;
import info.openrocket.core.preferences.ApplicationPreferences;
import info.openrocket.core.preset.ComponentPreset;
import info.openrocket.core.preset.ComponentPreset.Type;

@Singleton
public class MockPreferences extends ApplicationPreferences {

	/**
	 * In memory and per instance: a node in the user preference store was shared with every other
	 * test JVM through the platform backing file, whose periodic syncs could drop it mid-test.
	 */
	private final java.util.prefs.Preferences NODE = new info.openrocket.core.util.InMemoryPreferences();

	@Override
	public boolean getBoolean(String key, boolean def) {
		return NODE.getBoolean(key, def);
	}

	@Override
	public void putBoolean(String key, boolean value) {
		NODE.putBoolean(key, value);
	}

	@Override
	public int getInt(String key, int def) {
		return NODE.getInt(key, def);
	}

	@Override
	public void putInt(String key, int value) {
		NODE.putInt(key, value);
	}

	@Override
	public double getDouble(String key, double def) {
		return NODE.getDouble(key, def);
	}

	@Override
	public void putDouble(String key, double value) {
		NODE.putDouble(key, value);
	}

	@Override
	public String getString(String key, String def) {
		return NODE.get(key, def);
	}

	@Override
	public void putString(String key, String value) {
		NODE.put(key, value);
	}

	@Override
	public String getString(String directory, String key, String def) {
		throw new UnsupportedOperationException("Not yet implemented");
	}

	@Override
	public void putString(String directory, String key, String value) {
		throw new UnsupportedOperationException("Not yet implemented");
	}

	@Override
	public java.util.prefs.Preferences getNode(String nodeName) {
		return NODE.node(nodeName);
	}

	@Override
	public java.util.prefs.Preferences getPreferences() {
		return NODE;
	}

	@Override
	public void addUserMaterial(Material m) {
		throw new UnsupportedOperationException("Not yet implemented");
	}

	@Override
	public Set<Material> getUserMaterials() {
		throw new UnsupportedOperationException("Not yet implemented");
	}

	@Override
	public void removeUserMaterial(Material m) {
		throw new UnsupportedOperationException("Not yet implemented");
	}

	@Override
	public void setComponentFavorite(ComponentPreset preset, Type type, boolean favorite) {
		throw new UnsupportedOperationException("Not yet implemented");
	}

	@Override
	public Set<String> getComponentFavorites(Type type) {
		throw new UnsupportedOperationException("Not yet implemented");
	}

}
