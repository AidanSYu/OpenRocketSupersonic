package info.openrocket.core.util;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.io.File;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;

/**
 * Locates repository-root assets (simvreal/, paper/) and decides where tests write their
 * artifacts.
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
 */
public final class TestRepo {

	/** System property that makes {@link #output(String)} target the real repository tree. */
	public static final String WRITE_PAPER_DATA_PROPERTY = "orp.test.writePaperData";

	private static final int MAX_DEPTH = 8;

	private static Path root;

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

	/** @return {@code relativePath} resolved against the repository root (may not exist) */
	public static Path path(String relativePath) {
		return root().resolve(relativePath);
	}

	/** @return the repository-root file, or {@code null} if it does not exist */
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
