package info.openrocket.swing.gui.util;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.charset.StandardCharsets;

import org.junit.jupiter.api.Test;

import info.openrocket.core.util.ProductInfo;
import info.openrocket.swing.communication.AssetHandler;
import info.openrocket.swing.communication.AssetHandler.UpdatePlatform;
import info.openrocket.swing.util.BaseTestCase;

/**
 * OpenRocket Plus must not share preferences with, or send users to, upstream OpenRocket.
 */
public class ForkIsolationTest extends BaseTestCase {

	private static String prefsXml(String nodeName) {
		return "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"no\"?>\n"
				+ "<!DOCTYPE preferences SYSTEM \"http://java.sun.com/dtd/preferences.dtd\">\n"
				+ "<preferences EXTERNAL_XML_VERSION=\"1.0\">\n"
				+ "  <root type=\"user\">\n"
				+ "    <map/>\n"
				+ "    <node name=\"" + nodeName + "\">\n"
				+ "      <map>\n"
				+ "        <entry key=\"locale\" value=\"fr\"/>\n"
				+ "      </map>\n"
				+ "      <node name=\"OpenRocket\">\n"
				+ "        <map/>\n"
				+ "      </node>\n"
				+ "    </node>\n"
				+ "  </root>\n"
				+ "</preferences>\n";
	}

	@Test
	public void testPreferencesNodeIsNotUpstreams() {
		assertEquals("OpenRocketPlus", ProductInfo.PREFERENCES_NODE);
	}

	@Test
	public void testUpstreamPreferencesExportIsImportedIntoForkNode() throws Exception {
		byte[] upstream = prefsXml("OpenRocket").getBytes(StandardCharsets.UTF_8);
		String result = new String(PreferencesImporter.retargetUpstreamNode(upstream, "OpenRocketPlus-test"),
				StandardCharsets.UTF_8);

		assertTrue(result.contains("<node name=\"OpenRocketPlus-test\">"), result);
		assertTrue(result.contains("key=\"locale\""), result);
		// Only the top-level node is renamed; a child node that happens to be named "OpenRocket" is kept
		assertTrue(result.contains("<node name=\"OpenRocket\">"), result);
		assertTrue(result.contains("preferences.dtd"), result);
	}

	@Test
	public void testForkPreferencesExportIsUnchanged() throws Exception {
		byte[] own = prefsXml("OpenRocketPlus").getBytes(StandardCharsets.UTF_8);
		assertArrayEquals(own, PreferencesImporter.retargetUpstreamNode(own, "OpenRocketPlus"));
	}

	@Test
	public void testInstallerLinksPointToForkReleases() {
		for (UpdatePlatform platform : UpdatePlatform.values()) {
			for (String version : new String[] { "1.0.0", "1.0.0-beta.2" }) {
				String url = AssetHandler.getInstallerURLForPlatform(platform, version);
				assertEquals(ProductInfo.PROJECT_URL + "/releases/tag/plus-" + version, url);
				assertFalse(url.contains("openrocket.info"), url);
			}
		}
	}
}
