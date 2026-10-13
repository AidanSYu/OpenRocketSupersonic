package info.openrocket.core.file.openrocket;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import info.openrocket.core.document.OpenRocketDocumentFactory;
import info.openrocket.core.document.StorageOptions;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.logging.ErrorSet;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.util.BaseTestCase;

/**
 * The explicit trailing-edge thickness of a fin set survives an .ork save and reload, and
 * fins that never set it write nothing new.
 */
public class FinSetTrailingEdgePersistenceTest extends BaseTestCase {

	@TempDir
	Path tempDir;

	private static Rocket rocket(double trailingEdgeThickness) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		BodyTube tube = new BodyTube(1.0, 0.05, 0.002);
		stage.addChild(tube);
		TrapezoidFinSet fins = new TrapezoidFinSet(4, 0.2, 0.1, 0.1, 0.1);
		fins.setThickness(0.004);
		fins.setCrossSection(FinSet.CrossSection.ROUNDED);
		fins.setTrailingEdgeThickness(trailingEdgeThickness);
		tube.addChild(fins);
		rocket.enableEvents();
		return rocket;
	}

	private static FinSet fins(Rocket rocket) {
		for (RocketComponent c : rocket) {
			if (c instanceof FinSet) {
				return (FinSet) c;
			}
		}
		throw new AssertionError("no fin set");
	}

	private static String save(Rocket rocket, OutputStream out) throws IOException {
		ByteArrayOutputStream buffer = new ByteArrayOutputStream();
		new OpenRocketSaver().save(buffer, OpenRocketDocumentFactory.createDocumentFromRocket(rocket),
				new StorageOptions(), new WarningSet(), new ErrorSet());
		if (out != null) {
			buffer.writeTo(out);
		}
		return buffer.toString(StandardCharsets.UTF_8);
	}

	private Rocket roundTrip(Rocket rocket) throws Exception {
		File file = tempDir.resolve("fins.ork").toFile();
		try (OutputStream out = new FileOutputStream(file)) {
			save(rocket, out);
		}
		return new GeneralRocketLoader(file).load().getRocket();
	}

	@Test
	public void trailingEdgeThicknessSurvivesSaveAndReload() throws Exception {
		// Before the fix the value was silently dropped on save.
		assertEquals(0.003, fins(roundTrip(rocket(0.003))).getTrailingEdgeThickness(), 1e-12);
	}

	@Test
	public void unknownTrailingEdgeThicknessWritesNothing() throws Exception {
		Rocket rocket = rocket(Double.NaN);
		assertFalse(save(rocket, null).contains("trailingedgethickness"));
		assertTrue(Double.isNaN(fins(roundTrip(rocket)).getTrailingEdgeThickness()));
	}
}
