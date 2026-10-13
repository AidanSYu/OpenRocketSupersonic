package info.openrocket.core.aerodynamics;

import java.nio.file.Path;

import info.openrocket.core.util.TestRepo;

/**
 * Output locations for benchmark tests that publish CSV or Markdown artifacts whose canonical
 * home is the repository's {@code paper/data} tree.
 * <p>
 * Paths are resolved through {@link TestRepo#output(String)}: by default they land under
 * {@code core/build/test-output/paper/data/...}, so an ordinary test run never rewrites
 * tracked files. The sweeps tier ({@code -Psweeps}) points them at the real
 * {@code paper/data} tree to regenerate the published artifacts. Never build these paths
 * from the working directory: Gradle runs tests from the module directory, so a bare
 * {@code Path.of("paper", "data")} would create a stray {@code core/paper/data} copy.
 */
public final class PaperData {

	private PaperData() {
	}

	/**
	 * @param parts path elements below {@code paper/data}, e.g. {@code "csv", "foo.csv"}
	 * @return absolute output path for that artifact; its parent directory exists
	 */
	public static Path resolve(String... parts) {
		return TestRepo.output("paper/data/" + String.join("/", parts));
	}

	/** @return output path for a file in {@code paper/data/csv}; its directory exists */
	public static Path csv(String fileName) {
		return resolve("csv", fileName);
	}

	/** @return output {@code paper/data/csv} directory, created if needed */
	public static Path csvDir() {
		return TestRepo.outputDir("paper/data/csv").toPath();
	}
}
