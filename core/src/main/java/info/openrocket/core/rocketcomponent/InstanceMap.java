package info.openrocket.core.rocketcomponent;

import java.util.AbstractMap;
import java.util.ArrayList;
import java.util.Collection;
import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.CopyOnWriteArrayList;

import info.openrocket.core.util.Transformation;

/**
 *
 * @author teyrana (aka Daniel Williams) <equipoise@gmail.com>
 *
 */
public class InstanceMap extends ConcurrentHashMap<RocketComponent, ArrayList<InstanceContext>> {

	/**
	 * Keys in insertion order, i.e. component-tree order. A RocketComponent hashes by its
	 * random UUID, so the hash map's own iteration order changes every time a design is
	 * loaded; the aerodynamic calculators sum per-component terms while iterating this map,
	 * and floating-point sums in a different order differ in the last bits, which made
	 * seeded simulations differ run to run.
	 */
	private final List<RocketComponent> insertionOrder = new CopyOnWriteArrayList<>();

	// =========== Public Functions ========================

	// public InstanceMap() {}

	@Override
	public ArrayList<InstanceContext> put(RocketComponent key, ArrayList<InstanceContext> value) {
		ArrayList<InstanceContext> previous = super.put(key, value);
		if (previous == null) {
			insertionOrder.add(key);
		}
		return previous;
	}

	@Override
	public ArrayList<InstanceContext> remove(Object key) {
		ArrayList<InstanceContext> previous = super.remove(key);
		if (previous != null) {
			insertionOrder.remove(key);
		}
		return previous;
	}

	@Override
	public void clear() {
		super.clear();
		insertionOrder.clear();
	}

	/**
	 * @return the components in insertion (component-tree) order; a snapshot
	 */
	public List<RocketComponent> keysInOrder() {
		List<RocketComponent> keys = new ArrayList<>(insertionOrder.size());
		for (RocketComponent key : insertionOrder) {
			if (containsKey(key)) {
				keys.add(key);
			}
		}
		return keys;
	}

	/**
	 * The entries in insertion (component-tree) order, so that sums over them are
	 * reproducible. A read-only snapshot.
	 */
	@Override
	public Set<Map.Entry<RocketComponent, ArrayList<InstanceContext>>> entrySet() {
		Set<Map.Entry<RocketComponent, ArrayList<InstanceContext>>> entries = new LinkedHashSet<>();
		for (RocketComponent key : insertionOrder) {
			ArrayList<InstanceContext> value = get(key);
			if (value != null) {
				entries.add(new AbstractMap.SimpleImmutableEntry<>(key, value));
			}
		}
		return Collections.unmodifiableSet(entries);
	}

	/**
	 * The values in insertion (component-tree) order. A read-only snapshot.
	 */
	@Override
	public Collection<ArrayList<InstanceContext>> values() {
		List<ArrayList<InstanceContext>> values = new ArrayList<>(insertionOrder.size());
		for (RocketComponent key : insertionOrder) {
			ArrayList<InstanceContext> value = get(key);
			if (value != null) {
				values.add(value);
			}
		}
		return Collections.unmodifiableList(values);
	}

	public int count(final RocketComponent key) {
		if (containsKey(key)) {
			return get(key).size();
		} else {
			return 0;
		}
	}

	public void emplace(final RocketComponent component, int number, final Transformation transform) {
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
