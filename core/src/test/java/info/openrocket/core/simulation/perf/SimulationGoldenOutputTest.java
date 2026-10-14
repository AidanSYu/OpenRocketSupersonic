package info.openrocket.core.simulation.perf;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import info.openrocket.core.util.TestRepo;

/**
 * Parity gate for performance work: every corpus flight and every bundled example simulation
 * (see {@link PerfCorpus}) must reproduce, bit for bit, the fingerprints recorded in
 * {@code perf-golden/corpus-fingerprints.txt} before the simulation optimisations.
 * <p>
 * The flights run sequentially in a fixed order. Until SymmetricComponentCalc's static
 * pressure-drag curve cache was keyed on the exact inputs of the curve (it used to quantise the
 * normalised profile to 1e-9), nearly identical noses of different vehicles shared whichever
 * curve was built first, so a flight's results depended on what flew before it in the same JVM
 * (Full Metal Jacket 1 moved when the corpus ran in parallel or in another order); the corpus is
 * now order independent, and the fixed order only keeps the run simple to reproduce.
 * <p>
 * Regenerate (only for an intentional physics change):
 * {@code SimulationPerfMain golden core/src/test/resources/perf-golden/corpus-fingerprints.txt - 1}.
 */
@Tag("slow")
public class SimulationGoldenOutputTest {

	@Test
	void corpusFlightsAreBitIdenticalToGolden() throws Exception {
		assumeTrue(TestRepo.find("simvreal/RasAero Sims") != null, "SimVReal corpus not present");
		PerfCorpus.init();
		List<String> expected = new ArrayList<>();
		try (InputStream in = getClass().getResourceAsStream("/perf-golden/corpus-fingerprints.txt")) {
			for (String l : new String(in.readAllBytes(), StandardCharsets.UTF_8).split("\n")) {
				if (!l.isBlank()) {
					expected.add(l);
				}
			}
		}
		List<String> actual = SimulationPerfMain.goldenLines(null, 1);
		Path out = TestRepo.output("perf-golden/corpus-fingerprints.actual.txt");
		Files.createDirectories(out.getParent());
		Files.write(out, actual, StandardCharsets.UTF_8);

		List<String> diffs = new ArrayList<>();
		for (int i = 0; i < Math.max(expected.size(), actual.size()); i++) {
			String e = i < expected.size() ? expected.get(i) : "<missing>";
			String a = i < actual.size() ? actual.get(i) : "<missing>";
			if (!e.equals(a)) {
				diffs.add("expected " + e + "\n  actual " + a);
			}
		}
		assertEquals(List.of(), diffs, diffs.size() + " flights differ from golden (actual output: " + out + ")");
	}
}
