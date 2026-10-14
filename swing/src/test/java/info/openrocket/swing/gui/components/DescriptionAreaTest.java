package info.openrocket.swing.gui.components;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;

import org.junit.jupiter.api.Test;

/**
 * The license dialog links to text files inside the jar; DescriptionArea copies such a resource to a temporary
 * file, which the desktop then opens by its extension.
 */
class DescriptionAreaTest {

	@Test
	void keepsFileNameAndExtension() {
		assertArrayEquals(new String[] { "LICENSE-", ".TXT" },
				DescriptionArea.tempFilePrefixAndSuffix("/LICENSE.TXT"));
		assertArrayEquals(new String[] { "THIRD_PARTY_NOTICES-", ".txt" },
				DescriptionArea.tempFilePrefixAndSuffix("/THIRD_PARTY_NOTICES.txt"));
	}

	@Test
	void dropsDirectoriesAndTreatsFilesWithoutExtensionAsText() {
		assertArrayEquals(new String[] { "LICENSE-", ".txt" },
				DescriptionArea.tempFilePrefixAndSuffix("/datafiles/components/database/LICENSE"));
		assertArrayEquals(new String[] { "LICENSE-", ".txt" },
				DescriptionArea.tempFilePrefixAndSuffix("/dejavu-font/LICENSE"));
	}

	@Test
	void shortNamesAreValidTempFilePrefixes() throws Exception {
		String[] parts = DescriptionArea.tempFilePrefixAndSuffix("/a.md");
		assertArrayEquals(new String[] { "a__-", ".md" }, parts);
		File f = File.createTempFile(parts[0], parts[1]);
		try {
			assertTrue(f.getName().startsWith("a__-") && f.getName().endsWith(".md"), f.getName());
		} finally {
			f.delete();
		}
	}
}
