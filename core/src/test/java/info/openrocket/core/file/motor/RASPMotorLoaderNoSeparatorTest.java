package info.openrocket.core.file.motor;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.io.StringReader;
import java.util.List;

import org.junit.jupiter.api.Test;

import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.util.BaseTestCase;

/**
 * RASP files need not separate motors with a comment line: the next motor's header ends
 * the previous motor's thrust curve.
 */
public class RASPMotorLoaderNoSeparatorTest extends BaseTestCase {

	private static final String TWO_MOTORS = """
			; two motors, no comment between them
			A8 18 70 3-5 0.0033 0.0164 Estes
			0.1 5.0
			0.2 10.0
			0.5 2.0
			0.6 0.0
			C6 18 70 3-5 0.0108 0.0258 Estes
			0.1 6.0
			0.3 14.0
			1.5 5.0
			1.9 0.0
			""";

	@Test
	public void consecutiveMotorsWithoutCommentLoad() throws IOException {
		// Before the fix the C6 header fell into the A8 curve and the whole file was rejected.
		List<ThrustCurveMotor.Builder> motors = new RASPMotorLoader().load(new StringReader(TWO_MOTORS), "test.eng",
				false);
		assertEquals(2, motors.size());
		ThrustCurveMotor first = motors.get(0).build();
		ThrustCurveMotor second = motors.get(1).build();
		assertEquals("A8", first.getDesignation());
		assertEquals("C6", second.getDesignation());
		assertEquals(0.6, first.getTimePoints()[first.getTimePoints().length - 1], 1e-9);
		assertEquals(1.9, second.getTimePoints()[second.getTimePoints().length - 1], 1e-9);
	}
}
