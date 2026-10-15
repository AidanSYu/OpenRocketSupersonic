package info.openrocket.core.communication;

import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.BuildProperties;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.StringReader;

import info.openrocket.core.file.simplesax.SimpleSAX;
import info.openrocket.core.logging.WarningSet;
import org.xml.sax.InputSource;

public class WelcomeInfoTest extends BaseTestCase {

    @Test
    public void testWelcomeInfo() throws Exception {
		// Test the welcome info for the current build version
		String version = BuildProperties.getVersion();
		if (!version.contains(UpdateInfoRetriever.snapshotTag)) {      // Ignore snapshot releases; they don't need release notes
			String welcomeInfo = WelcomeInfoRetriever.retrieveWelcomeInfo();
			assertNotNull(welcomeInfo, "Current release version not present in release notes");
			assertFalse(welcomeInfo.isEmpty(), "Body of release notes is empty");
		}

		// Test the release info for a bogus release version
		String welcomeInfo = WelcomeInfoRetriever.retrieveWelcomeInfo("bogus release");
		assertNull(welcomeInfo);
    }

	/**
	 * The welcome dialog shows the ReleaseNotes.md section whose id equals the build version.
	 * The inherited upstream OpenRocket sections include versions 0.9.x, 1.0.0 and 1.1.x, which
	 * OpenRocket Plus versions reuse; their ids carry an "openrocket-" prefix so that an
	 * OpenRocket Plus build never shows OpenRocket's notes.
	 */
	@Test
	public void testPlusVersionsSelectPlusSections() throws Exception {
		String beta = WelcomeInfoRetriever.retrieveWelcomeInfo("1.0.0-beta.1");
		assertNotNull(beta, "1.0.0-beta.1 must have release notes");
		assertTrue(beta.contains("OpenRocket Plus 1.0.0-beta.1"), beta);

		String[] plusVersions = { "1.0.0", "1.0.1", "1.1.0", "1.1.5", "1.1.9", "0.9.0", "0.9.6" };
		for (String version : plusVersions) {
			String notes = WelcomeInfoRetriever.retrieveWelcomeInfo(version);
			// Either no section yet, or an OpenRocket Plus section: never upstream's notes
			assertTrue(notes == null || notes.contains("OpenRocket Plus " + version),
					"Version " + version + " selected a non-OpenRocket Plus section: " + notes);
		}

		// The upstream sections are still present under their prefixed ids
		String upstream = WelcomeInfoRetriever.retrieveWelcomeInfo("openrocket-1.0.0");
		assertNotNull(upstream);
		assertTrue(upstream.contains("OpenRocket 1.0.0"), upstream);
	}

	/** Section selection is by exact id, and a later OpenRocket Plus 1.0.0 section would be chosen. */
	@Test
	public void testSectionSelectionIsExact() throws Exception {
		String notes = "<body>"
				+ "<div>Release Notes</div>"
				+ "<div id=\"1.0.0\">OpenRocket Plus 1.0.0 notes</div>"
				+ "<div id=\"1.0.0-beta.1\">OpenRocket Plus 1.0.0-beta.1 notes</div>"
				+ "<div id=\"openrocket-1.0.0\">OpenRocket 1.0.0 notes</div>"
				+ "</body>";
		assertEquals("OpenRocket Plus 1.0.0 notes", select(notes, "1.0.0"));
		assertEquals("OpenRocket Plus 1.0.0-beta.1 notes", select(notes, "1.0.0-beta.1"));
		assertEquals("OpenRocket 1.0.0 notes", select(notes, "openrocket-1.0.0"));
		assertNull(select(notes, "1.0"));
	}

	private static String select(String xml, String version) throws Exception {
		ReleaseNotesHandler handler = new ReleaseNotesHandler(version);
		SimpleSAX.readXML(new InputSource(new StringReader(xml)), handler, new WarningSet());
		return handler.getReleaseNotes();
	}
}
