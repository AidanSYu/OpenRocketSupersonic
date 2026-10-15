package info.openrocket.core.util;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.io.File;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;

/**
 * Locates repository-root assets (paper/) and the external validation corpus (simvreal/), and
 * decides where tests write their artifacts.
 * <p>
 * Gradle runs each module's tests with the working directory set to that module, while the
 * validation assets live at the repository root. The root is found by walking up from
 * {@code user.dir} to the nearest {@code settings.gradle}, so lookups behave the same from
 * Gradle, an IDE, or any git worktree, and never depend on a developer's absolute path.
 * <p>
 * Output: by default every artifact goes under {@code core/build/test-output/}, mirroring its
 * repository-relative path, so a test run never modifies tracked files. Only the sweeps tier
 * ({@code -Psweeps}, which sets {@value #WRITE_PAPER_DATA_PROPERTY}) writes into the real
 * {@code paper/data} tree.
 * <p>
 * Validation corpus: the SimVReal flight corpus ({@code simvreal/}: third-party RASAero rocket
 * files, motor files and reports) is not distributed with the source. Any path under
 * {@code simvreal/} passed to {@link #path}, {@link #find} or {@link #require} is resolved against
 * {@link #validationDataRoot()}, the first directory holding {@code simvreal/} among:
 * <ol>
 * <li>the system property, else the environment variable, {@value #VALIDATION_DATA_PROPERTY}
 * (Gradle sets the property from {@code -PvalidationData}, {@code -DORP_VALIDATION_DATA} or the
 * environment variable);</li>
 * <li>the repository root itself (a local, git-ignored copy);</li>
 * <li>a sibling checkout of the private data repository, {@code ../openrocket-plus-private}.</li>
 * </ol>
 * When none holds it, {@link #find} returns {@code null} and {@link #require} skips the calling
 * test, so a checkout without the corpus builds and tests cleanly.
 */
public final class TestRepo {

	/** System property that makes {@link #output(String)} target the real repository tree. */
	public static final String WRITE_PAPER_DATA_PROPERTY = "orp.test.writePaperData";

	/** System property / environment variable naming the directory that contains simvreal/. */
	public static final String VALIDATION_DATA_PROPERTY = "ORP_VALIDATION_DATA";

	/** Top-level directory of the external validation corpus. */
	public static final String VALIDATION_DIR = "simvreal";

	/** Name of the private data repository, looked for next to the repository root. */
	public static final String SIBLING_DATA_REPOSITORY = "openrocket-plus-private";

	private static final int MAX_DEPTH = 8;

	private static Path root;
	private static Path validationRoot;
	private static boolean validationResolved;

	private TestRepo() {
	}

	/**
	 * @return the repository root: the nearest directory at or above {@code user.dir} holding
	 *         {@code settings.gradle}, or {@code user.dir} if there is none
	 */
	public static synchronized Path root() {
		if (root == null) {
			Path start = Paths.get(System.getProperty("user.dir")).toAbsolutePath();
			Path current = start;
			for (int i = 0; i <= MAX_DEPTH && current != null; i++) {
				if (Files.isRegularFile(current.resolve("settings.gradle"))) {
					root = current;
					return root;
				}
				current = current.getParent();
			}
			root = start;
		}
		return root;
	}

	/**
	 * @return the directory that contains the validation corpus ({@code simvreal/}), or
	 *         {@code null} when it is not available (see the class comment for the search order)
	 */
	public static synchronized Path validationDataRoot() {
		if (!validationResolved) {
			validationResolved = true;
			validationRoot = locateValidationData();
		}
		return validationRoot;
	}

	/** @return true when the validation corpus ({@code simvreal/}) is available */
	public static boolean hasValidationData() {
		return validationDataRoot() != null;
	}

	/** Skip the calling test when the validation corpus is not available. */
	public static void assumeValidationData() {
		assumeTrue(hasValidationData(), "validation corpus (simvreal/) not available, skipping; set "
				+ VALIDATION_DATA_PROPERTY + " to the directory that contains simvreal/");
	}

	private static Path locateValidationData() {
		String configured = System.getProperty(VALIDATION_DATA_PROPERTY);
		if (configured == null || configured.isBlank()) {
			configured = System.getenv(VALIDATION_DATA_PROPERTY);
		}
		if (configured != null && !configured.isBlank()) {
			Path p = Paths.get(configured.trim()).toAbsolutePath().normalize();
			if (Files.isDirectory(p.resolve(VALIDATION_DIR))) {
				return p;
			}
			// Also accept the simvreal/ directory itself
			if (p.getFileName() != null && VALIDATION_DIR.equals(p.getFileName().toString())
					&& Files.isDirectory(p)) {
				return p.getParent();
			}
			System.err.println(VALIDATION_DATA_PROPERTY + "=" + configured + " does not contain "
					+ VALIDATION_DIR + "/; validation corpus tests will be skipped");
			return null;
		}
		if (Files.isDirectory(root().resolve(VALIDATION_DIR))) {
			return root();
		}
		Path parent = root().getParent();
		if (parent != null) {
			Path sibling = parent.resolve(SIBLING_DATA_REPOSITORY);
			if (Files.isDirectory(sibling.resolve(VALIDATION_DIR))) {
				return sibling;
			}
		}
		return null;
	}

	private static boolean isValidationPath(String relativePath) {
		String p = relativePath.replace('\\', '/');
		return p.equals(VALIDATION_DIR) || p.startsWith(VALIDATION_DIR + "/");
	}

	/**
	 * @return {@code relativePath} resolved against the repository root, or for a path under
	 *         {@code simvreal/} against {@link #validationDataRoot()} (may not exist)
	 */
	public static Path path(String relativePath) {
		if (isValidationPath(relativePath)) {
			Path data = validationDataRoot();
			if (data != null) {
				return data.resolve(relativePath);
			}
		}
		return root().resolve(relativePath);
	}

	/** @return the repository-root (or validation-corpus) file, or {@code null} if it does not exist */
	public static File find(String relativePath) {
		File f = path(relativePath).toFile();
		return f.exists() ? f : null;
	}

	/**
	 * Resolve a repository-root asset, skipping (not failing) the calling test when it is
	 * absent, e.g. in a source distribution without the validation data.
	 */
	public static File require(String relativePath) {
		File f = path(relativePath).toFile();
		assumeTrue(f.exists(), "validation asset not present, skipping: " + f);
		return f;
	}

	/** @return true when tests should write artifacts into the tracked repository tree */
	public static boolean writesTrackedData() {
		return Boolean.getBoolean(WRITE_PAPER_DATA_PROPERTY);
	}

	/** @return the directory that repository-relative output paths are resolved against */
	public static Path outputRoot() {
		if (writesTrackedData()) {
			return root();
		}
		return root().resolve("core").resolve("build").resolve("test-output");
	}

	/**
	 * Output location for an artifact whose canonical home is {@code relativePath} in the
	 * repository (e.g. {@code "paper/data/csv/foo.csv"}). Parent directories are created.
	 */
	public static Path output(String relativePath) {
		Path p = outputRoot().resolve(relativePath);
		try {
			Files.createDirectories(p.getParent());
		} catch (IOException e) {
			throw new UncheckedIOException(e);
		}
		return p;
	}

	/**
	 * Directory for scratch reports that never belong in the repository tree, e.g.
	 * {@code reportDir("simvreal-outliers")} is {@code core/build/reports/simvreal-outliers}.
	 * It is created if needed.
	 */
	public static File reportDir(String name) {
		Path p = root().resolve("core").resolve("build").resolve("reports").resolve(name);
		try {
			Files.createDirectories(p);
		} catch (IOException e) {
			throw new UncheckedIOException(e);
		}
		return p.toFile();
	}

	/** Like {@link #output(String)} but for a directory, which is created. */
	public static File outputDir(String relativePath) {
		Path p = outputRoot().resolve(relativePath);
		try {
			Files.createDirectories(p);
		} catch (IOException e) {
			throw new UncheckedIOException(e);
		}
		return p.toFile();
	}
}
