package info.openrocket.core.file.rasaero;

import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;

import java.io.IOException;
import java.io.StringReader;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import info.openrocket.core.file.motor.RASPMotorLoader;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.util.BaseTestCase;

/**
 * Motors added to the RASAero motor cache must stay findable across imports, and a lookup that
 * fails must not leave a cache that hides motors added later.
 */
public class RASAeroMotorsLoaderCacheTest extends BaseTestCase {

	private static final String MOTOR = """
			; test motor
			Z99 18 70 3-5 0.0033 0.0164 TestMfg
			0.1 5.0
			0.2 10.0
			0.6 0.0
			""";

	@BeforeEach
	public void clear() {
		RASAeroMotorsLoader.clearAllMotors();
	}

	@AfterEach
	public void cleanUp() {
		RASAeroMotorsLoader.clearAllMotors();
	}

	private static ThrustCurveMotor testMotor() throws IOException {
		return new RASPMotorLoader().load(new StringReader(MOTOR), "test.eng", false).get(0).build();
	}

	@Test
	public void addedMotorIsFoundAndSurvivesTheEndOfAnImport() throws IOException {
		ThrustCurveMotor motor = testMotor();
		RASAeroMotorsLoader.addMotorToCache(motor);

		assertSame(motor, RASAeroMotorsLoader.getMotorFromRASAero("Z99  (TestMfg)", new WarningSet()));
		// The end of every RASAero import drops the cached motor database
		RASAeroMotorsLoader.clearDatabaseMotors();
		assertSame(motor, RASAeroMotorsLoader.getMotorFromRASAero("Z99  (TestMfg)", new WarningSet()),
				"explicitly added motors must survive the end of an import");
	}

	@Test
	public void motorAddedAfterAFailedLookupIsFound() throws IOException {
		assertNull(RASAeroMotorsLoader.getMotorFromRASAero("Z99  (TestMfg)", new WarningSet()),
				"test premise: the motor is not known yet");
		ThrustCurveMotor motor = testMotor();
		RASAeroMotorsLoader.addMotorToCache(motor);
		assertSame(motor, RASAeroMotorsLoader.getMotorFromRASAero("Z99  (TestMfg)", new WarningSet()),
				"a failed lookup must not leave a cache that hides motors added later");
	}
}
