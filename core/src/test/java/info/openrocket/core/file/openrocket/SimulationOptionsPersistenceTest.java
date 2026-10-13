package info.openrocket.core.file.openrocket;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.document.OpenRocketDocumentFactory;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.document.StorageOptions;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.file.RocketLoadException;
import info.openrocket.core.logging.ErrorSet;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.simulation.SimulationOptions;
import info.openrocket.core.util.BaseTestCase;

/**
 * The RASAero nozzle exit diameters and the forced-turbulent boundary layer flag change how a
 * simulation flies, so they must survive saving and reloading a document. Documents that do
 * not use them must save without any element upstream OpenRocket does not know.
 */
public class SimulationOptionsPersistenceTest extends BaseTestCase {

	@TempDir
	Path tempDir;

	/** A minimal rocket without motors, so reloading needs no motor database. */
	private static Rocket plainRocket() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		BodyTube tube = new BodyTube(0.5, 0.025, 0.001);
		stage.addChild(tube);
		TrapezoidFinSet fins = new TrapezoidFinSet();
		fins.setFinCount(3);
		tube.addChild(fins);
		rocket.enableEvents();
		return rocket;
	}

	private static OpenRocketDocument documentWithSimulation(Rocket rocket) {
		OpenRocketDocument doc = OpenRocketDocumentFactory.createDocumentFromRocket(rocket);
		doc.addSimulation(new Simulation(doc, rocket));
		return doc;
	}

	@Test
	public void nozzleDiametersAndTurbulenceSurviveRoundTrip() {
		OpenRocketDocument doc = documentWithSimulation(plainRocket());
		SimulationOptions options = doc.getSimulation(0).getOptions();
		options.setNozzleExitDiameterForStage(0, 0.031);
		options.setNozzleExitDiameterForStage(2, 0.052);
		options.setForceTurbulentBL(true);

		SimulationOptions reloaded = saveAndLoad(doc).getSimulation(0).getOptions();

		assertEquals(0.031, reloaded.getNozzleExitDiameterForStage(0), 1e-12);
		assertTrue(Double.isNaN(reloaded.getNozzleExitDiameterForStage(1)), "unset stage must stay unset");
		assertEquals(0.052, reloaded.getNozzleExitDiameterForStage(2), 1e-12);
		assertTrue(reloaded.isForceTurbulentBL());
	}

	@Test
	public void defaultOptionsWriteNoNewElements() {
		String xml = saveToString(documentWithSimulation(plainRocket()));
		assertTrue(xml.contains("<conditions>"), "test premise: the simulation is saved");
		assertFalse(xml.contains("nozzleexitdiameter"));
		assertFalse(xml.contains("forceturbulentbl"));
		assertFalse(xml.contains("leadingedgebevellength"));
		assertFalse(xml.contains("hexagonal"));
	}

	@Test
	public void defaultOptionsReloadAsDefault() {
		SimulationOptions reloaded = saveAndLoad(documentWithSimulation(plainRocket())).getSimulation(0).getOptions();
		for (int stage = 0; stage <= SimulationOptions.MAX_NOZZLE_EXIT_DIAMETER_STAGE; stage++) {
			assertTrue(Double.isNaN(reloaded.getNozzleExitDiameterForStage(stage)));
		}
		assertFalse(reloaded.isForceTurbulentBL());
	}

	@Test
	public void equalsComparesForceTurbulentBL() {
		SimulationOptions a = new SimulationOptions();
		SimulationOptions b = a.clone();
		assertEquals(a, b);
		b.setForceTurbulentBL(true);
		assertNotEquals(a, b, "options differing only in the turbulence flag must not be equal");
		assertEquals(b, b.clone(), "the flag must be copied by clone()");
	}

	private static String saveToString(OpenRocketDocument doc) {
		ByteArrayOutputStream out = new ByteArrayOutputStream();
		try {
			new OpenRocketSaver().save(out, doc, new StorageOptions(), new WarningSet(), new ErrorSet());
		} catch (IOException e) {
			fail("Failed to save test document: " + e.getMessage());
		}
		return out.toString(StandardCharsets.UTF_8);
	}

	private OpenRocketDocument saveAndLoad(OpenRocketDocument doc) {
		File file = tempDir.resolve("sim-options.ork").toFile();
		try (OutputStream out = new FileOutputStream(file)) {
			new OpenRocketSaver().save(out, doc, new StorageOptions(), new WarningSet(), new ErrorSet());
		} catch (IOException e) {
			fail("Failed to save test document: " + e.getMessage());
		}
		try {
			return new GeneralRocketLoader(file).load();
		} catch (RocketLoadException e) {
			fail("Failed to load test document: " + e.getMessage());
		}
		return null;
	}
}
