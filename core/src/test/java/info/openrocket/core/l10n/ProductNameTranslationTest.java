package info.openrocket.core.l10n;

import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Properties;
import java.util.regex.Pattern;

import org.junit.jupiter.api.Test;

import info.openrocket.core.util.ProductInfo;

/**
 * Where the English message names the product ("OpenRocket Plus"), every translation must too;
 * a translation still saying plain "OpenRocket" there names the upstream program instead.
 */
public class ProductNameTranslationTest {

	private static final String[] LANGUAGES = { "ar", "cs", "de", "es", "fr", "it", "ja", "nl", "pl", "pt", "ru",
			"tr", "uk", "zh" };

	/** "OpenRocket" not followed by the rest of the product name (" Plus" or, in compounds, "-Plus"). */
	private static final Pattern UPSTREAM_NAME = Pattern.compile("OpenRocket(?![ -]Plus)");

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

	private static Properties load(String name) throws IOException {
		// ISO-8859-1 decoding keeps the ASCII product name intact in the UTF-8 bundles too.
		try (InputStream in = ProductNameTranslationTest.class.getResourceAsStream("/l10n/" + name)) {
			assertNotNull(in, name);
			Properties p = new Properties();
			p.load(in);
			return p;
		}
	}
}
