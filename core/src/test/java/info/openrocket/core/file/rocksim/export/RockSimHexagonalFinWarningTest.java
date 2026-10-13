package info.openrocket.core.file.rocksim.export;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.ByteArrayOutputStream;

import org.junit.jupiter.api.Test;

import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.document.OpenRocketDocumentFactory;
import info.openrocket.core.document.StorageOptions;
import info.openrocket.core.logging.ErrorSet;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.util.BaseTestCase;

/**
 * RockSim has no hexagonal fin cross section; exporting one as square must be reported.
 */
public class RockSimHexagonalFinWarningTest extends BaseTestCase {

	private static OpenRocketDocument document(FinSet.CrossSection crossSection) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		BodyTube tube = new BodyTube(0.5, 0.025, 0.001);
		stage.addChild(tube);
		TrapezoidFinSet fins = new TrapezoidFinSet();
		fins.setName("Hex fins");
		fins.setCrossSection(crossSection);
		tube.addChild(fins);
		rocket.enableEvents();
		return OpenRocketDocumentFactory.createDocumentFromRocket(rocket);
	}

	private static WarningSet export(OpenRocketDocument doc) throws Exception {
		WarningSet warnings = new WarningSet();
		new RockSimSaver().save(new ByteArrayOutputStream(), doc, new StorageOptions(), warnings, new ErrorSet());
		return warnings;
	}

	@Test
	public void hexagonalFinsAreReported() throws Exception {
		WarningSet warnings = export(document(FinSet.CrossSection.HEXAGONAL));
		assertEquals(1, warnings.size());
		assertTrue(warnings.iterator().next().toString().contains("Hex fins"));
	}

	@Test
	public void supportedCrossSectionsAreNotReported() throws Exception {
		assertTrue(export(document(FinSet.CrossSection.AIRFOIL)).isEmpty());
	}
}
