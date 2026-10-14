package info.openrocket.core.rocketcomponent;

import java.util.AbstractMap;
import java.util.ArrayList;
import java.util.Collection;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

import info.openrocket.core.util.Transformation;

/**
 * The active component instances of a configuration, keyed by component.
 * <p>
 * Iterates in insertion order, i.e. component-tree order. A RocketComponent hashes by its
 * random UUID, so a hash map's own iteration order changes every time a design is loaded;
 * the aerodynamic calculators sum per-component terms while iterating this map, and
 * floating-point sums in a different order differ in the last bits, which made seeded
 * simulations differ run to run. The map is therefore a synchronized LinkedHashMap
 * behind the {@link AbstractMap} interface: every mutator (including the Map default
 * methods putIfAbsent, compute, merge, ... and putAll) goes through {@link #put} and
 * {@link #remove(Object)}, and every view (entrySet, keySet, values, forEach) is a
 * read-only snapshot in insertion order.
 *
 * @author teyrana (aka Daniel Williams) <equipoise@gmail.com>
 *
 */
public class InstanceMap extends AbstractMap<RocketComponent, ArrayList<InstanceContext>> {

	private final Map<RocketComponent, ArrayList<InstanceContext>> map = new LinkedHashMap<>();

	/**
	 * The read-only {@link #entrySet()} / {@link #keySet()} snapshots of the current
	 * mappings, built on first request and dropped by every put/remove/clear. The
	 * aerodynamic calculators iterate the entries several times per evaluation, and the map
	 * only changes when the configuration does.
	 */
	private Set<Map.Entry<RocketComponent, ArrayList<InstanceContext>>> entrySnapshot;
	private Set<RocketComponent> keySnapshot;

	// =========== Public Functions ========================

	@Override
	public synchronized ArrayList<InstanceContext> put(RocketComponent key, ArrayList<InstanceContext> value) {
		if (key == null || value == null) {
			throw new NullPointerException();
		}
		invalidateSnapshots();
		return map.put(key, value);
	}

	private void invalidateSnapshots() {
		entrySnapshot = null;
		keySnapshot = null;
	}

	@Override
	public synchronized ArrayList<InstanceContext> get(Object key) {
		return map.get(key);
	}

	@Override
	public synchronized boolean containsKey(Object key) {
		return map.containsKey(key);
	}

	@Override
	public synchronized ArrayList<InstanceContext> remove(Object key) {
		invalidateSnapshots();
		return map.remove(key);
	}

	@Override
	public synchronized void clear() {
		invalidateSnapshots();
		map.clear();
	}

	@Override
	public synchronized int size() {
		return map.size();
	}

	@Override
	public synchronized boolean isEmpty() {
		return map.isEmpty();
	}

	/**
	 * @return the components in insertion (component-tree) order; a snapshot
	 */
	public synchronized List<RocketComponent> keysInOrder() {
		return new ArrayList<>(map.keySet());
	}

	/**
	 * The entries in insertion (component-tree) order, so that sums over them are
	 * reproducible. A read-only snapshot.
	 */
	@Override
	public synchronized Set<Map.Entry<RocketComponent, ArrayList<InstanceContext>>> entrySet() {
		if (entrySnapshot == null) {
			Set<Map.Entry<RocketComponent, ArrayList<InstanceContext>>> entries = new LinkedHashSet<>();
			for (Map.Entry<RocketComponent, ArrayList<InstanceContext>> e : map.entrySet()) {
				entries.add(new AbstractMap.SimpleImmutableEntry<>(e.getKey(), e.getValue()));
			}
			entrySnapshot = Collections.unmodifiableSet(entries);
		}
		return entrySnapshot;
	}

	/**
	 * The keys in insertion (component-tree) order. A read-only snapshot.
	 */
	@Override
	public synchronized Set<RocketComponent> keySet() {
		if (keySnapshot == null) {
			keySnapshot = Collections.unmodifiableSet(new LinkedHashSet<>(map.keySet()));
		}
		return keySnapshot;
	}

	/**
	 * The values in insertion (component-tree) order. A read-only snapshot.
	 */
	@Override
	public synchronized Collection<ArrayList<InstanceContext>> values() {
		return Collections.unmodifiableList(new ArrayList<>(map.values()));
	}

	public int count(final RocketComponent key) {
		if (containsKey(key)) {
			return get(key).size();
		} else {
			return 0;
		}
	}

	public synchronized void emplace(final RocketComponent component, int number, final Transformation transform) {
		if (!containsKey(component)) {
			put(component, new ArrayList<>());
		}

		final InstanceContext context = new InstanceContext(component, number, transform);
		get(component).add(context);
	}

	public List<InstanceContext> getInstanceContexts(final RocketComponent key) {
		return get(key);
	}

	// this is primarily for debugging.
	@Override
	public String toString() {
		StringBuffer buffer = new StringBuffer();
		int outerIndex = 0;
		buffer.append(">> Printing InstanceMap:\n");
		for (Map.Entry<RocketComponent, ArrayList<InstanceContext>> entry : entrySet()) {
			final RocketComponent key = entry.getKey();
			final ArrayList<InstanceContext> contexts = entry.getValue();
			buffer.append(String.format("....[% 2d]:[%s]\n", outerIndex, key.getName()));
			outerIndex++;

			int innerIndex = 0;
			for (InstanceContext ctxt : contexts) {
				buffer.append(String.format("........[@% 2d][% 2d]  %s\n", innerIndex, ctxt.instanceNumber,
						ctxt.getLocation().toPreciseString()));
				innerIndex++;
			}
		}

		return buffer.toString();
	}

	// =========== Instance Member Variables ========================

	// =========== Private Instance Functions ========================

}
