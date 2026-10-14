package info.openrocket.core.rocketcomponent;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.ArrayList;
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
