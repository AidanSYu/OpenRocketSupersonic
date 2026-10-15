package info.openrocket.core.compare;

import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.io.PrintWriter;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import info.openrocket.core.file.motor.GeneralMotorLoader;
import info.openrocket.core.motor.ThrustCurveMotor;

/**
 * Paths, output and small helpers shared by the comparison harness. The same source compiles
 * against stock OpenRocket and against OpenRocket Plus; everything that differs between the two
 * lives in {@link Compat}.
 *
 * <p>Gradle does not forward {@code -D} options to test JVMs, so settings come from system
 * properties set by the snippet {@code install.sh} appends to the tree's build file
 * ({@code -PcompareData=...}, {@code -PcompareThreads=...}, {@code -PcompareMode=...}) or from
 * environment variables of the same meaning.
 */
public final class CompareEnv {

	private CompareEnv() {
	}

	/** Reads a setting: system property {@code compare.<name>}, else environment {@code COMPARE_<NAME>}. */
	public static String setting(String name, String def) {
		String v = System.getProperty("compare." + name);
		if (v == null || v.isBlank()) {
			v = System.getenv("COMPARE_" + name.toUpperCase(Locale.ROOT));
		}
		return v == null || v.isBlank() ? def : v;
	}

	public static int threads() {
		return Integer.parseInt(setting("threads", "1"));
	}

	/** The directory holding {@code simvreal/} (third-party validation files, never in the repository). */
	public static File dataRoot() {
		List<String> candidates = new ArrayList<>();
		candidates.add(setting("data", null));
		candidates.add(System.getProperty("ORP_VALIDATION_DATA"));
		candidates.add(System.getenv("ORP_VALIDATION_DATA"));
		candidates.add(System.getProperty("user.home") + "/orp/private-data");
		candidates.add(System.getProperty("user.home") + "/code/openrocket-plus-private");
		for (String c : candidates) {
			if (c != null && new File(c, "simvreal").isDirectory()) {
				return new File(c);
			}
		}
		return null;
	}

	/** A file under {@link #dataRoot()}, or null. */
	public static File data(String relative) {
		File root = dataRoot();
		if (root == null) {
			return null;
		}
		File f = new File(root, relative);
		return f.exists() ? f : null;
	}

	/**
	 * Public inputs copied from the OpenRocket Plus repository by {@code install.sh} into
	 * {@code <tree>/compare-inputs/} (the RASAero published-table metadata, the sounding-rocket
	 * .ork files), so both trees read byte-identical inputs.
	 */
	public static File input(String relative) {
		for (File base : new File[] { new File("compare-inputs"), new File("../compare-inputs") }) {
			File f = new File(base, relative);
			if (f.exists()) {
				return f;
			}
		}
		return null;
	}

	/** Output directory {@code core/build/test-output/compare-upstream/<variant>/}. */
	public static File outDir() {
		File base = new File("build/test-output/compare-upstream/" + Compat.VARIANT);
		if (!new File("build.gradle").exists() && new File("core/build.gradle").exists()) {
			base = new File("core/build/test-output/compare-upstream/" + Compat.VARIANT);
		}
		base.mkdirs();
		return base;
	}

	public static PrintWriter writer(String name) throws IOException {
		File f = new File(outDir(), name);
		System.out.println("[compare] writing " + f.getAbsolutePath());
		return new PrintWriter(Files.newBufferedWriter(f.toPath(), StandardCharsets.UTF_8));
	}

	public static String fmt(String format, Object... args) {
		return String.format(Locale.ROOT, format, args);
	}

	/** CSV field: quoted when it contains a comma or quote. */
	public static String csv(String s) {
		if (s == null) {
			return "";
		}
		if (s.contains(",") || s.contains("\"") || s.contains("\n")) {
			return "\"" + s.replace("\"", "\"\"").replace("\n", " ") + "\"";
		}
		return s;
	}

	/**
	 * Loads the motors of an engine file (RASP .eng or RockSim .rse) in file order, skipping
	 * motors that do not load or build (the policy of OpenRocket Plus's SimVReal benchmark).
	 * A RASP file is split into its motors first (comment lines, header, data lines up to the next
	 * comment or header: OpenRocket Plus's RASPMotorLoader rule) and each motor is read with the
	 * program's own loader, because stock OpenRocket's loader rejects a whole file when one motor
	 * in it is malformed.
	 */
	public static List<ThrustCurveMotor> loadMotors(File file) {
		List<ThrustCurveMotor> out = new ArrayList<>();
		if (file == null || !file.exists()) {
			return out;
		}
		try {
			byte[] all = Files.readAllBytes(file.toPath());
			if (!file.getName().toLowerCase(Locale.ROOT).endsWith(".eng")) {
				return loadMotors(all, file.getName());
			}
			for (String block : raspBlocks(new String(all, StandardCharsets.ISO_8859_1))) {
				out.addAll(loadMotors(block.getBytes(StandardCharsets.ISO_8859_1), file.getName()));
			}
		} catch (IOException e) {
			System.out.println("[compare] could not load " + file + ": " + e.getMessage());
		}
		return out;
	}

	/** Splits RASP text into one block per motor (its leading comment lines, header and data lines). */
	static List<String> raspBlocks(String text) {
		List<String> blocks = new ArrayList<>();
		String[] lines = text.split("\r?\n", -1);
		int i = 0;
		while (i < lines.length) {
			StringBuilder b = new StringBuilder();
			while (i < lines.length && (lines[i].isEmpty() || lines[i].charAt(0) == ';')) {
				b.append(lines[i++]).append('\n');
			}
			if (i >= lines.length) {
				break;
			}
			b.append(lines[i++]).append('\n');
			while (i < lines.length && (lines[i].isEmpty() || lines[i].charAt(0) != ';') && !isRaspHeader(lines[i])) {
				b.append(lines[i++]).append('\n');
			}
			blocks.add(b.toString());
		}
		return blocks;
	}

	private static boolean isRaspHeader(String line) {
		String[] pieces = line.trim().split("\\s+");
		if (pieces.length != 7) {
			return false;
		}
		try {
			Double.parseDouble(pieces[0]);
			return false;
		} catch (NumberFormatException e) {
			return true;
		}
	}

	/** Loads the motors of an engine file given as text (name decides the format). */
	public static List<ThrustCurveMotor> loadMotors(byte[] content, String name) {
		List<ThrustCurveMotor> out = new ArrayList<>();
		try (InputStream in = new java.io.ByteArrayInputStream(content)) {
			for (ThrustCurveMotor.Builder b : new GeneralMotorLoader().load(in, name)) {
				try {
					out.add(b.build());
				} catch (Exception ignored) {
					// unbuildable entry
				}
			}
		} catch (IOException e) {
			System.out.println("[compare] could not load " + name + ": " + e.getMessage());
		}
		return out;
	}
}
