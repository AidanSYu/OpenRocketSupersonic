package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import org.junit.jupiter.api.Test;

/**
 * Deterministic material lookup of the (inert) {@link AeroelasticModel}: a name that
 * contains several table patterns must resolve to the most specific one, not to
 * whichever a HashMap happened to iterate first.
 */
public class AeroelasticMaterialLookupTest {

	@Test
	void mostSpecificPatternWins() {
		assertEquals(3.0e9, AeroelasticModel.getShearModulus("Kraft phenolic tube"), 0);
		assertEquals(5.5e9, AeroelasticModel.getShearModulus("g10 fiberglass (1/8 in)"), 0);
		assertEquals(0.7e9, AeroelasticModel.getShearModulus("Aircraft birch plywood"), 0);
		assertEquals(25.0e9, AeroelasticModel.getShearModulus("carbon fiber laminate"), 0);
	}

	@Test
	void modelIsInert() {
		double q = 1.0e7; // far above any rocket's dynamic pressure
		assertFalse(q > AeroelasticModel.Q_THRESHOLD);
	}
}
