package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.io.File;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import info.openrocket.core.campaign.Campaign;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestRepo;

/**
 * Apogee sensitivity of each flight to each drag component, for the compensating-error analysis.
 * <p>
 * Every modelled single-stage flight of RASAero II's published table (the 24 SimVReal flights and 6
 * outside the corpus) is flown with production defaults and then with one drag component scaled by
 * {@link #SCALE}: skin friction, body pressure drag (nose, transitions, protuberances), fin pressure
 * drag (thickness wave, edge and face drag) and base drag. The elasticity d ln(apogee) / d ln(component)
 * of each flight, combined with the signed component biases measured on wind-tunnel and range data
 * (docs/validation/ledger.csv), gives the apogee error those component biases alone would cause;
 * {@code paper/data/analysis/corpus_component_bias/component_bias.py} compares it with the flight
 * residuals. Output: {@code build/test-output/campaign/component-sensitivity.tsv}. Run with
 * ORP_CAMPAIGN=1.
 */
@Tag("campaign")
public class CorpusComponentSensitivityCampaignTest extends BaseTestCase {

	static final double SCALE = 1.10;

	record Variant(String name, Runnable apply) {
	}

	static List<Variant> variants() {
		return List.of(new Variant("baseline", () -> {
		}), new Variant("friction", () -> AblationConfig.frictionCdScale = SCALE),
				new Variant("bodyPressure", () -> AblationConfig.bodyPressureCdScale = SCALE),
				new Variant("finPressure", () -> AblationConfig.finPressureCdScale = SCALE),
				new Variant("base", () -> AblationConfig.baseCdScale = SCALE));
	}

	@BeforeAll
	static void setup() {
		Campaign.requireEnabled();
		SimVRealBenchmarkTest.setup();
		RASAeroPublishedComparisonTest.loadMotors();
	}

	@AfterAll
	static void tearDown() {
		AblationConfig.reset();
	}

	@Test
	void sensitivities() throws Exception {
		File meta = TestRepo.require(RASAeroPublishedComparisonTest.METADATA);
		assumeTrue(TestRepo.find("simvreal/RasAero Sims") != null, "validation data not present");
		List<RASAeroPublishedComparisonTest.Flight> flights = new ArrayList<>();
		List<File> inputs = new ArrayList<>();
		for (RASAeroPublishedComparisonTest.Flight f : RASAeroPublishedComparisonTest.readMetadata(meta)) {
			File input = f.input().isBlank() ? null : TestRepo.find(f.input());
			if (input != null && !f.name().startsWith("MESOS")) {
				flights.add(f);
				inputs.add(input);
			}
		}
		try (PrintWriter w = Campaign.writer("component-sensitivity.tsv")) {
			w.println("variant\tscale\tflight\tset\trecord\treal_ft\tcompared_ft\tgeometric_ft\tmax_mach\tstatus");
			for (Variant v : variants()) {
				AblationConfig.reset();
				v.apply().run();
				List<RASAeroPublishedComparisonTest.Flown> flown = Campaign.parallel(v.name(), flights.size(),
						i -> RASAeroPublishedComparisonTest.fly(inputs.get(i), flights.get(i).baro(), 300_000));
				AblationConfig.reset();
				for (int i = 0; i < flights.size(); i++) {
					RASAeroPublishedComparisonTest.Flight f = flights.get(i);
					RASAeroPublishedComparisonTest.Flown r = flown.get(i);
					String status = r.error != null ? "ERROR " + r.error : r.terminal.isEmpty() ? "ok" : r.terminal;
					w.printf(Locale.ROOT, "%s\t%.2f\t%s\t%s\t%s\t%.0f\t%.1f\t%.1f\t%.3f\t%s%n", v.name(),
							v.name().equals("baseline") ? 1.0 : SCALE, f.name(), f.set(), f.record(), f.realFt(),
							r.comparedFt, r.apogeeM * 3.28084, r.maxMach, status.replace('\t', ' '));
				}
				w.flush();
			}
		}
	}
}
