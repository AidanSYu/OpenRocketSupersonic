package info.openrocket.core.file.rasaero.importt;

import java.io.File;

import info.openrocket.core.util.TestRepo;

/**
 * Locates SimVReal validation assets (CDX1 rocket definitions, .eng motor files) in the
 * external validation corpus (see {@link TestRepo#validationDataRoot()}), regardless of the working directory a test happens to
 * run in. Thin wrapper over {@link TestRepo}.
 */
public final class SimVRealTestFiles {

	private SimVRealTestFiles() {
		// utility
	}

	/**
	 * Resolve a path expressed relative to the repository root.
	 *
	 * @param relativePath e.g. {@code "simvreal/RasAero Sims/Torrent.CDX1"}
	 * @return the existing file, or {@code null} if it cannot be found
	 */
	public static File find(String relativePath) {
		return TestRepo.find(relativePath);
	}

	/**
	 * Resolve a CDX1 rocket definition by bare filename.
	 *
	 * @param filename e.g. {@code "Torrent.CDX1"}
	 * @return the existing file, or {@code null} if it cannot be found
	 */
	public static File findCdx1(String filename) {
		return find("simvreal/RasAero Sims/" + filename);
	}

	/**
	 * Resolve a validation asset, skipping (not failing) the calling test when it is absent,
	 * e.g. in a checkout without the external validation corpus (see {@link TestRepo}).
	 *
	 * @param relativePath e.g. {@code "simvreal/Docs/Mesos/MESOS 293K Flight.CDX1"}
	 * @return the existing file
	 */
	public static File require(String relativePath) {
		return TestRepo.require(relativePath);
	}

	/** Like {@link #findCdx1(String)}, but skips the calling test when the file is absent. */
	public static File requireCdx1(String filename) {
		return require("simvreal/RasAero Sims/" + filename);
	}

	/**
	 * Absolute path for a repo-root-relative asset, or {@code null} when absent.
	 * Convenience for call sites that thread a {@code String} path around.
	 */
	public static String findPath(String relativePath) {
		File f = find(relativePath);
		return f == null ? null : f.getAbsolutePath();
	}
}
