package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import org.junit.jupiter.api.Test;

import info.openrocket.core.util.TestRepo;

/**
 * The public SimVReal flight table ({@value #TABLE}) and the case table that
 * {@link SimVRealBenchmarkTest} flies must agree: same flights, same measured apogees, record
 * types and RASAero II predictions. The table is what documents the benchmark in a checkout
 * without the (third-party, not redistributed) rocket files, so it runs in the default tier and
 * needs no validation corpus.
 */
public class SimVRealFlightTableTest {

	static final String TABLE = "paper/data/csv/simvreal_flight_corpus.csv";

	@Test
	void flightTableMatchesBenchmarkCases() throws Exception {
		File table = TestRepo.find(TABLE);
		assertNotNull(table, TABLE + " is missing");
		List<String> lines = Files.readAllLines(table.toPath(), StandardCharsets.UTF_8);
		List<String> header = null;
		Map<String, Map<String, String>> byFile = new HashMap<>();
		for (String line : lines) {
			if (line.isBlank() || line.startsWith("#")) {
				continue;
			}
			List<String> cells = split(line);
			if (header == null) {
				header = cells;
				continue;
			}
			Map<String, String> row = new HashMap<>();
			for (int i = 0; i < header.size(); i++) {
				row.put(header.get(i), i < cells.size() ? cells.get(i) : "");
			}
			if ("SimVReal".equals(row.get("benchmark"))) {
				String file = row.get("corpus_file");
				byFile.put(file.substring(file.lastIndexOf('/') + 1), row);
			}
		}
		List<SimVRealBenchmarkTest.ValidationCase> cases = SimVRealBenchmarkTest.getValidationCases();
		assertEquals(cases.size(), byFile.size(), "flight count");
		for (SimVRealBenchmarkTest.ValidationCase c : cases) {
			Map<String, String> row = byFile.get(c.cdx1File);
			assertNotNull(row, c.cdx1File + " is not in " + TABLE);
			assertEquals(c.rocketName, row.get("benchmark_name"), c.cdx1File);
			assertEquals(c.realAltitudeFt, Double.parseDouble(row.get("real_apogee_ft")), 0.0, c.cdx1File);
			assertEquals(c.rasAeroAltitudeFt, Double.parseDouble(row.get("rasaero2_prediction_ft")), 0.0, c.cdx1File);
			assertEquals(c.dataSource, row.get("record"), c.cdx1File);
			assertEquals(c.isMultiStage, Boolean.parseBoolean(row.get("multi_stage")), c.cdx1File);
		}
	}

	/** Split one CSV line (double-quoted cells may contain commas; "" is a literal quote). */
	static List<String> split(String line) {
		List<String> out = new ArrayList<>();
		StringBuilder cell = new StringBuilder();
		boolean quoted = false;
		for (int i = 0; i < line.length(); i++) {
			char ch = line.charAt(i);
			if (quoted) {
				if (ch == '"' && i + 1 < line.length() && line.charAt(i + 1) == '"') {
					cell.append('"');
					i++;
				} else if (ch == '"') {
					quoted = false;
				} else {
					cell.append(ch);
				}
			} else if (ch == '"') {
				quoted = true;
			} else if (ch == ',') {
				out.add(cell.toString());
				cell.setLength(0);
			} else {
				cell.append(ch);
			}
		}
		out.add(cell.toString());
		return out;
	}
}
