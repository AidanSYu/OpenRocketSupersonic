package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.BufferedInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.InputStream;
import java.util.List;
import java.util.concurrent.Callable;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceLock;

import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.document.OpenRocketDocumentFactory;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.file.DatabaseMotorFinder;
import info.openrocket.core.file.DocumentLoadingContext;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.file.motor.RASPMotorLoader;
import info.openrocket.core.file.rasaero.RASAeroMotorsLoader;
import info.openrocket.core.file.rasaero.importt.RASAeroLoader;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.simulation.FlightData;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestParallel;
import info.openrocket.core.util.TestRepo;

/**
 * SimVReal readiness depends on the batch benchmark being reproducible.
 * These checks guard against loader-path and cross-run state drift for Qu8k,
 * which is sensitive enough to expose hidden inconsistency.
 */
// Shares the JVM-global RASAeroMotorsLoader cache; must not mutate it concurrently
// with SimVRealBenchmarkTest et al., hence the shared exclusive resource lock.
@ResourceLock("AERO_CPU_HEAVY")
public class SimVRealImportPathConsistencyTest extends BaseTestCase {

	private static final double FT_PER_M = 3.28084;

	@AfterAll
	static void clearRASAeroMotorCache() {
		// The motor cache is JVM-global; leaving this class's motors in it keeps them
		// alive for every later test class in the same fork.
		RASAeroMotorsLoader.clearAllMotors();
	}

	@BeforeAll
	static void loadMotors() {
		// Clear the JVM-global RASAero motor cache so this class binds only its own
		// rasp.eng curves regardless of which test class ran before it.
		RASAeroMotorsLoader.clearAllMotors();
		loadMotorsIntoRasaeroCache(TestRepo.path("simvreal/rasp.eng").toString());
	}

	@Test
	void testQu8kGeneralLoaderMatchesDirectRasaeroLoader() throws Exception {
		// Independent flights: fly them concurrently (TestParallel).
		List<Double> apogees = TestParallel.map(List.<Callable<Double>>of(
				() -> simulateFeet(loadWithGeneralLoader("Qu8k.CDX1")),
				() -> simulateFeet(loadDirectRasaero("Qu8k.CDX1"))), Callable::call);
		double viaGeneralLoader = apogees.get(0);
		double viaDirectLoader = apogees.get(1);

		assertEquals(viaDirectLoader, viaGeneralLoader, viaDirectLoader * 0.01,
				String.format("Qu8k apogee differs by import path: general=%.0f ft direct=%.0f ft",
						viaGeneralLoader, viaDirectLoader));
	}

	@Test
	void testQu8kFreshRunMatchesSequentialRun() throws Exception {
		// The fresh run and the prior-run sequence are independent; fly them concurrently
		// (TestParallel). The sequence itself stays sequential.
		List<Double> apogees = TestParallel.map(List.<Callable<Double>>of(
				() -> simulateFeet(loadWithGeneralLoader("Qu8k.CDX1")),
				() -> {
					// Reproduce the benchmark neighborhood: Don't Debate This runs immediately before Qu8k.
					simulateFeet(loadWithGeneralLoader("DontDebateThisN5800MinDia.CDX1"));
					return simulateFeet(loadWithGeneralLoader("Qu8k.CDX1"));
				}), Callable::call);
		double freshQu8k = apogees.get(0);
		double qu8kAfterPriorRun = apogees.get(1);

		assertEquals(freshQu8k, qu8kAfterPriorRun, freshQu8k * 0.01,
				String.format("Qu8k apogee drifted after a prior batch run: fresh=%.0f ft afterPrior=%.0f ft",
						freshQu8k, qu8kAfterPriorRun));
	}

	@Test
	void testQu8kExplicitMaximumAngleMatchesImportedDefault() throws Exception {
		List<Double> apogees = TestParallel.map(List.<Callable<Double>>of(
				() -> simulateFeet(loadDirectRasaero("Qu8k.CDX1"), false),
				() -> simulateFeet(loadDirectRasaero("Qu8k.CDX1"), true)), Callable::call);
		double importedDefault = apogees.get(0);
		double explicitThreeDegrees = apogees.get(1);

		assertEquals(importedDefault, explicitThreeDegrees, importedDefault * 0.01,
				String.format("Qu8k apogee drifted when explicitly setting max angle step: default=%.0f ft explicit=%.0f ft",
						importedDefault, explicitThreeDegrees));
	}

	private static void loadMotorsIntoRasaeroCache(String path) {
		File file = new File(path);
		if (!file.exists()) {
			return;
		}
		try (InputStream stream = new FileInputStream(file)) {
			RASPMotorLoader loader = new RASPMotorLoader();
			List<ThrustCurveMotor.Builder> builders = loader.load(stream, "rasp.eng");
			for (ThrustCurveMotor.Builder builder : builders) {
				try {
					RASAeroMotorsLoader.addMotorToCache(builder.build());
				} catch (Exception ignored) {
					// Ignore duplicate/invalid cache entries; we only need the usable curves loaded.
				}
			}
		} catch (Exception ignored) {
			// If a local rasp.eng is unavailable, the tests below will fail with a clearer message.
		}
	}

	private OpenRocketDocument loadWithGeneralLoader(String cdx1File) throws Exception {
		File cdx1 = findSimvrealFile(cdx1File);
		assertTrue(cdx1.exists(), "CDX1 file not found: " + cdx1.getAbsolutePath());
		return new GeneralRocketLoader(cdx1).load();
	}

	private OpenRocketDocument loadDirectRasaero(String cdx1File) throws Exception {
		File cdx1 = findSimvrealFile(cdx1File);
		assertTrue(cdx1.exists(), "CDX1 file not found: " + cdx1.getAbsolutePath());

		OpenRocketDocument doc = OpenRocketDocumentFactory.createEmptyRocket();
		DocumentLoadingContext context = new DocumentLoadingContext();
		context.setOpenRocketDocument(doc);
		context.setMotorFinder(new DatabaseMotorFinder());

		RASAeroLoader loader = new RASAeroLoader();
		try (InputStream stream = new BufferedInputStream(new FileInputStream(cdx1))) {
			loader.loadFromStream(context, stream, cdx1File.replace(".CDX1", ""));
		}
		return doc;
	}

	private double simulateFeet(OpenRocketDocument doc) throws Exception {
		return simulateFeet(doc, true);
	}

	private double simulateFeet(OpenRocketDocument doc, boolean setMaximumAngle) throws Exception {
		Simulation sim = doc.getSimulation(0);
		sim.getOptions().setTimeStep(0.05);
		if (setMaximumAngle) {
			sim.getOptions().setMaximumStepAngle(Math.toRadians(3.0));
		}
		sim.simulate();

		FlightData data = sim.getSimulatedData();
		return data.getMaxAltitude() * FT_PER_M;
	}

	private File findSimvrealFile(String cdx1File) {
		return TestRepo.require("simvreal/RasAero Sims/" + cdx1File);
	}
}
