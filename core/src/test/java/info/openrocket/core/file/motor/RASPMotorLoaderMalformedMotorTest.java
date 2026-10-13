package info.openrocket.core.file.motor;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.io.IOException;
import java.io.StringReader;
import java.util.List;

import org.junit.jupiter.api.Test;

import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.util.BaseTestCase;

/**
 * A malformed motor in a multi-motor RASP file is skipped as a whole: it must neither abort
 * the other motors nor be loaded with a thrust curve cut off at the bad line.
 */
public class RASPMotorLoaderMalformedMotorTest extends BaseTestCase {

	private static final String GOOD_A = """
			; first good motor
			A8 18 70 3-5 0.0033 0.0164 Estes
			0.1 5.0
			0.2 10.0
			0.5 2.0
			0.6 0.0
			""";

	private static final String BAD_DATA_LINE = """
			; malformed data line in the middle of the curve
			B4 18 70 2-4 0.006 0.02 Estes
			0.1 3.0
			0.2 12.0
			0.3 9.0 extra
			0.8 4.0
			1.2 0.0
			""";

	private static final String GOOD_C = """
			; second good motor
			C6 18 70 3-5 0.0108 0.0258 Estes
			0.1 6.0
			0.3 14.0
			1.5 5.0
			1.9 0.0
			""";

	private static List<ThrustCurveMotor.Builder> load(String content) throws IOException {
		return new RASPMotorLoader().load(new StringReader(content), "test.eng", false);
	}

	@Test
	public void motorWithBadDataLineIsSkippedEntirely() throws IOException {
		List<ThrustCurveMotor.Builder> motors = load(GOOD_A + BAD_DATA_LINE + GOOD_C);

		assertEquals(2, motors.size(), "only the two well-formed motors may be loaded");
		ThrustCurveMotor first = motors.get(0).build();
		ThrustCurveMotor second = motors.get(1).build();
		assertEquals("A8", first.getDesignation());
		assertEquals("C6", second.getDesignation());
		double[] time = second.getTimePoints();
		assertEquals(1.9, time[time.length - 1], 1e-12,
				"the motor after the malformed one must keep its complete thrust curve");
	}

	@Test
	public void motorWithBadHeaderIsSkipped() throws IOException {
		String badHeader = """
				; header with a missing field
				D12 24 70 3-5 0.021 Estes
				0.1 10.0
				0.5 12.0
				1.6 0.0
				""";
		List<ThrustCurveMotor.Builder> motors = load(badHeader + GOOD_C);
		assertEquals(1, motors.size());
		assertEquals("C6", motors.get(0).build().getDesignation());
	}

	@Test
	public void fileWithOnlyMalformedMotorsStillFails() {
		assertThrows(IOException.class, () -> load(BAD_DATA_LINE),
				"a file from which no motor can be read must report the error, as upstream does");
	}
}
