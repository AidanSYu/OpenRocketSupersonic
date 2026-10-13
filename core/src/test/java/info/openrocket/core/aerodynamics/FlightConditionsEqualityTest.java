package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;

import org.junit.jupiter.api.Test;

import info.openrocket.core.util.ModID;

/**
 * equals / hashCode / modID consistency of {@link FlightConditions} for the
 * drag-model state that was added after the original fields.
 */
public class FlightConditionsEqualityTest {

	@Test
	void equalsSeesForceTurbulentBoundaryLayer() {
		FlightConditions a = new FlightConditions(null);
		FlightConditions b = a.clone();
		assertEquals(a, b);
		assertEquals(a.hashCode(), b.hashCode());
		b.setForceTurbulentBL(true);
		assertNotEquals(a, b);
	}

	@Test
	void equalsSeesNozzleAreaRatio() {
		FlightConditions a = new FlightConditions(null);
		FlightConditions b = a.clone();
		assertEquals(a, b, "both NaN");
		b.setNozzleAreaRatio(0.4);
		assertNotEquals(a, b);
		a.setNozzleAreaRatio(0.4);
		assertEquals(a, b);
	}

	@Test
	void plumeStateParticipatesInEqualsAndModID() {
		FlightConditions a = new FlightConditions(null);
		FlightConditions b = a.clone();
		ModID before = b.getModID();
		assertNotNull(before);

		b.setPlumeState(true, 0.08, 0.05, 0.1);
		assertNotEquals(a, b);
		assertNotSame(before, b.getModID(), "setPlumeState must bump the modID");

		ModID afterSet = b.getModID();
		b.setPlumeState(true, 0.08, 0.05, 0.1);
		assertSame(afterSet, b.getModID(), "unchanged plume state must not bump the modID");

		b.clearPlumeState();
		assertEquals(a, b);
		assertNotSame(afterSet, b.getModID());
	}
}
