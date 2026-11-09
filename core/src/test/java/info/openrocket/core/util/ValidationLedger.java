package info.openrocket.core.util;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.util.Locale;

/**
 * Records the comparison points behind every row of the validation summary.
 * <p>
 * A validation test calls {@link #point} once per model-versus-reference comparison it makes. The
 * points go to {@code core/build/validation-ledger/<row>.tsv}; {@code scripts/validation_table.py}
 * computes each row's statistics (n, mean |relative error|, signed mean, worst point) from them with
 * one set of definitions and renders the validation table of SUPERSONIC_MODELING.md, so the numbers
 * in the documentation are generated from the test run rather than copied by hand. The row ids,
 * datasets, gates and data-independence classes live in {@code docs/validation/rows.csv}.
 * <p>
 * The first write to a row in a JVM truncates the row's file, so a rerun replaces the points instead
 * of appending to them; a test that computes the same row twice calls {@link #begin} to start over.
 * A row must be written by one test class, which keeps it in one test fork.
 */
public final class ValidationLedger {

	private ValidationLedger() {
	}

	private static Path dir() {
		return TestRepo.root().resolve("core/build/validation-ledger");
	}

	private static final java.util.Set<String> STARTED = new java.util.HashSet<>();

	/** Clears the points of {@code row}; the next {@link #point} starts it afresh. */
	public static synchronized void begin(String row) {
		STARTED.add(row);
		try {
			Files.createDirectories(dir());
			Files.writeString(dir().resolve(row + ".tsv"), "label\tmodel\treference\n", StandardCharsets.UTF_8);
		} catch (IOException e) {
			throw new UncheckedIOException(e);
		}
	}

	/**
	 * One comparison of a model value with its reference value (wind-tunnel, range or flight data,
	 * or an exact solution). The relative error is (model - reference) / |reference|.
	 */
	public static synchronized void point(String row, String label, double model, double reference) {
		Path file = dir().resolve(row + ".tsv");
		if (!STARTED.contains(row)) {
			begin(row);
		}
		String line = String.format(Locale.ROOT, "%s\t%.10g\t%.10g%n", label.replace('\t', ' '), model, reference);
		try {
			Files.writeString(file, line, StandardCharsets.UTF_8, StandardOpenOption.APPEND);
		} catch (IOException e) {
			throw new UncheckedIOException(e);
		}
	}
}
