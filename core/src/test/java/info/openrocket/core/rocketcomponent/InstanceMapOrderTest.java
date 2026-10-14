package info.openrocket.core.rocketcomponent;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.junit.jupiter.api.Test;

import info.openrocket.core.document.Simulation;
import info.openrocket.core.simulation.FlightDataBranch;
import info.openrocket.core.simulation.FlightDataType;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestRockets;
import info.openrocket.core.util.Transformation;

/**
 * InstanceMap iterates in component-tree order. Components hash by a random UUID, so a hash
 * order changes every time a design is loaded, and the aerodynamic sums taken over this map
 * then differ in the last bits from one load to the next.
 */
public class InstanceMapOrderTest extends BaseTestCase {

	@Test
	public void iteratesInInsertionOrder() {
		InstanceMap map = new InstanceMap();
		List<RocketComponent> inserted = new ArrayList<>();
		for (int i = 0; i < 40; i++) {
			BodyTube tube = new BodyTube();
			inserted.add(tube);
			map.emplace(tube, 0, Transformation.IDENTITY);
		}
		map.emplace(inserted.get(3), 1, Transformation.IDENTITY);

		List<RocketComponent> viaEntries = new ArrayList<>();
		for (Map.Entry<RocketComponent, ArrayList<InstanceContext>> e : map.entrySet()) {
			viaEntries.add(e.getKey());
		}
		assertEquals(inserted, viaEntries);
		assertEquals(inserted, map.keysInOrder());
		assertEquals(2, map.count(inserted.get(3)));

		map.remove(inserted.get(0));
		inserted.remove(0);
		assertEquals(inserted, map.keysInOrder());
		List<ArrayList<InstanceContext>> values = new ArrayList<>(map.values());
		assertEquals(inserted.size(), values.size());
		assertEquals(inserted.get(0), values.get(0).get(0).component);

		map.clear();
		assertEquals(0, map.keysInOrder().size());
	}

	/**
	 * Every way of adding a key keeps the insertion order, and every view and traversal
	 * follows it: a key added through a Map default method (putIfAbsent, computeIfAbsent,
	 * merge, putAll) must not drop out of the ordered views the aerodynamic sums use.
	 */
	@Test
	public void everyMutatorAndViewKeepsInsertionOrder() {
		InstanceMap map = new InstanceMap();
		List<RocketComponent> inserted = new ArrayList<>();
		for (int i = 0; i < 12; i++) {
			inserted.add(new BodyTube());
		}
		map.putIfAbsent(inserted.get(0), new ArrayList<>());
		map.computeIfAbsent(inserted.get(1), k -> new ArrayList<>());
		map.merge(inserted.get(2), new ArrayList<>(), (a, b) -> a);
		map.compute(inserted.get(3), (k, v) -> new ArrayList<>());
		Map<RocketComponent, ArrayList<InstanceContext>> rest = new LinkedHashMap<>();
		for (int i = 4; i < inserted.size(); i++) {
			rest.put(inserted.get(i), new ArrayList<>());
		}
		map.putAll(rest);

		assertEquals(inserted, map.keysInOrder());
		assertEquals(inserted, new ArrayList<>(map.keySet()));
		List<RocketComponent> viaEntries = new ArrayList<>();
		for (Map.Entry<RocketComponent, ArrayList<InstanceContext>> e : map.entrySet()) {
			viaEntries.add(e.getKey());
		}
		assertEquals(inserted, viaEntries);
		List<RocketComponent> viaForEach = new ArrayList<>();
		map.forEach((k, v) -> viaForEach.add(k));
		assertEquals(inserted, viaForEach);
		assertEquals(inserted.size(), map.values().size());

		assertTrue(map.remove(inserted.get(5), map.get(inserted.get(5))));
		inserted.remove(5);
		assertEquals(inserted, map.keysInOrder());
		assertFalse(map.containsKey(null));
		assertThrows(UnsupportedOperationException.class, () -> map.keySet().clear());
	}

	/** The same design built twice (fresh component IDs) flies bit-identically. */
	@Test
	public void sameDesignBuiltTwiceFliesIdentically() throws Exception {
		assertEquals(flight(), flight());
	}

	private static List<Double> flight() throws Exception {
		Rocket rocket = TestRockets.makeFalcon9Heavy();
		Simulation sim = new Simulation(rocket);
		sim.getOptions().setISAAtmosphere(true);
		sim.getOptions().setTimeStep(0.05);
		sim.getOptions().setRandomSeed(0x51A7EA);
		rocket.getSelectedConfiguration().setAllStages();
		sim.setFlightConfigurationId(rocket.getSelectedConfiguration().getFlightConfigurationID());
		sim.simulate();
		FlightDataBranch branch = sim.getSimulatedData().getBranch(0);
		List<Double> values = new ArrayList<>(branch.get(FlightDataType.TYPE_ALTITUDE));
		values.addAll(branch.get(FlightDataType.TYPE_DRAG_COEFF));
		values.addAll(branch.get(FlightDataType.TYPE_CP_LOCATION));
		return values;
	}
}
