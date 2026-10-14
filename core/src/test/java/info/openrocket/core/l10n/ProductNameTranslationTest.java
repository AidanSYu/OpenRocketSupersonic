package info.openrocket.core.l10n;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.io.InputStream;
import java.io.StringReader;
import java.nio.ByteBuffer;
import java.nio.charset.CharacterCodingException;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.Properties;
import java.util.regex.Pattern;

import org.junit.jupiter.api.Test;

import info.openrocket.core.util.ProductInfo;

/**
 * Where the English message names the product ("OpenRocket Plus"), a translation that names a
 * program must name it too; one still saying plain "OpenRocket" there names the upstream program. This
 * includes the Arabic transliteration and misspelt variants ("Open Rocket", "OPENROCKET",
 * "OpenRoket").
 */
public class ProductNameTranslationTest {

	private static final String[] LANGUAGES = { "ar", "cs", "de", "es", "fr", "it", "ja", "nl", "pl", "pt", "ru",
			"tr", "uk", "zh" };

	/**
	 * Any spelling of the upstream name (Latin, case- and space-insensitive, or the Arabic
	 * transliterations) not followed by the rest of the product name.
	 */
	private static final Pattern UPSTREAM_NAME = Pattern.compile(
			"(?i)(open\\s?ro[a-z]*ket|openiocket|\u0623\u0648\u0628\u0646\u0631?\u0648?\u0643\u062a)(?![ -](plus|\u0628\u0644\u0633))");

	@Test
	public void translationsNameTheProductWhereEnglishDoes() throws IOException {
		Properties english = load("messages.properties");
		List<String> productKeys = new ArrayList<>();
		for (String key : english.stringPropertyNames()) {
			if (english.getProperty(key).contains(ProductInfo.PRODUCT_NAME)) {
				productKeys.add(key);
			}
		}
		assertTrue(productKeys.size() > 10, "expected the English bundle to name the product");

		List<String> stale = new ArrayList<>();
		for (String lang : LANGUAGES) {
			Properties translated = load("messages_" + lang + ".properties");
			for (String key : productKeys) {
				String value = translated.getProperty(key);
				if (value != null && UPSTREAM_NAME.matcher(value).find()) {
					stale.add(lang + ": " + key);
				}
			}
		}
		assertTrue(stale.isEmpty(), "translations still naming plain OpenRocket: " + stale);
	}

	@Test
	public void upstreamNamePatternCoversTheKnownVariants() {
		for (String v : new String[] { "OpenRocket", "Open Rocket", "OPEN ROCKET", "OPENROCKET", "OpenRoket",
				"Openiocket", "\u0623\u0648\u0628\u0646\u0631\u0648\u0643\u062a", "\u0623\u0648\u0628\u0646\u0631\u0643\u062a" }) {
			assertTrue(UPSTREAM_NAME.matcher("x " + v + " y").find(), v);
		}
		for (String v : new String[] { "OpenRocket Plus", "OpenRocket-Plus",
				"\u0623\u0648\u0628\u0646\u0631\u0648\u0643\u062a \u0628\u0644\u0633" }) {
			assertFalse(UPSTREAM_NAME.matcher("x " + v + " y").find(), v);
		}
	}

	private static Properties load(String name) throws IOException {
		// The bundles are UTF-8 or ISO-8859-1; decode strictly as UTF-8 and fall back.
		try (InputStream in = ProductNameTranslationTest.class.getResourceAsStream("/l10n/" + name)) {
			assertNotNull(in, name);
			byte[] bytes = in.readAllBytes();
			String text;
			try {
				text = StandardCharsets.UTF_8.newDecoder().decode(ByteBuffer.wrap(bytes)).toString();
			} catch (CharacterCodingException e) {
				text = new String(bytes, StandardCharsets.ISO_8859_1);
			}
			Properties p = new Properties();
			p.load(new StringReader(text));
			return p;
		}
	}
}
