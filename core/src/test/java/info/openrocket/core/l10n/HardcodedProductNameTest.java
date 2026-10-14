package info.openrocket.core.l10n;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

import org.junit.jupiter.api.Test;

/**
 * User-visible strings outside the l10n bundles must name OpenRocket Plus, not the upstream
 * program. String literals in the core and swing sources that say plain "OpenRocket" are only
 * allowed for the attribution to upstream (About and License dialogs, ProductInfo), the
 * OpenRocket component-file format, and internal log and exception messages.
 */
public class HardcodedProductNameTest {

	private static final Pattern STRING_LITERAL = Pattern.compile("\"((?:[^\"\\\\]|\\\\.)*)\"");
	private static final Pattern UPSTREAM_NAME = Pattern.compile("(?<![\\w.-])OpenRocket(?![\\w-]| Plus)");

	/** Source files whose plain "OpenRocket" literals are attribution to upstream or internal messages. */
	private static final Set<String> ALLOWED_FILES = Set.of(
			"AboutDialog.java", "LicenseDialog.java", "ProductInfo.java", "PreferencesImporter.java",
			"OpenRocketCore.java", "JarInJarStarter.java",
			// "OpenRocket component file" names the .orc file format
			"ComponentPresetEditor.java");

	@Test
	public void userVisibleLiteralsNameTheProduct() throws IOException {
		Path root = projectRoot();
		List<String> stale = new ArrayList<>();
		for (String module : new String[] { "core/src/main/java", "swing/src/main/java" }) {
			try (Stream<Path> files = Files.walk(root.resolve(module))) {
				for (Path file : (Iterable<Path>) files.filter(p -> p.toString().endsWith(".java"))::iterator) {
					if (ALLOWED_FILES.contains(file.getFileName().toString())) {
						continue;
					}
					List<String> lines = Files.readAllLines(file, StandardCharsets.UTF_8);
					for (int i = 0; i < lines.size(); i++) {
						String line = lines.get(i).trim();
						if (line.startsWith("//") || line.startsWith("*") || line.startsWith("/*")) {
							continue;
						}
						Matcher m = STRING_LITERAL.matcher(line);
						while (m.find()) {
							if (UPSTREAM_NAME.matcher(m.group(1)).find()) {
								stale.add(file.getFileName() + ":" + (i + 1));
							}
						}
					}
				}
			}
		}
		assertTrue(stale.isEmpty(), "string literals naming plain OpenRocket: " + stale);
	}

	private static Path projectRoot() {
		Path dir = Path.of("").toAbsolutePath();
		while (dir != null && !Files.exists(dir.resolve("settings.gradle"))) {
			dir = dir.getParent();
		}
		assertTrue(dir != null, "project root not found");
		return dir;
	}
}
