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
 * Prediction matrix for cross-validating the corpus-sized constants.
 * <p>
 * Several base-drag and friction constants were sized against the SimVReal flights (see
 * SUPERSONIC_MODELING.md, "Calibrated and corpus-sized constants"), so the corpus error with them
 * is partly in-sample. They are off by default since 2026-11, on the evidence of this campaign. This campaign flies every modelled single-stage flight
 * of RASAero II's published table (the 24 SimVReal flights and 6 flights outside the corpus) under
 * a grid of values of those constants, and under named switch configurations that remove them.
 * {@code paper/data/analysis/corpus_cross_validation/cross_validate.py} then refits the constants
 * inside each cross-validation fold and scores the held-out flights.
 * <p>
 * Each flight is scored as {@link RASAeroPublishedComparisonTest} scores it (barometric records as
 * standard-atmosphere altimeter readings). The knobs are global, so configurations run one at a time
 * and the flights of one configuration run in parallel. Output:
 * {@code build/test-output/campaign/crossval-<shard>.tsv}, one row per configuration and flight.
 * Run with ORP_CAMPAIGN=1; CAMPAIGN_SHARD splits the configurations.
 */
@Tag("campaign")
public class CorpusCrossValidationCampaignTest extends BaseTestCase {

	/** Values of the generic finned-base Mach factor at M 0.8 (production 0.30). */
	static final double[] SUBSONIC_LEVEL = { 0.0, 0.15, 0.30, 0.45, 0.60 };
	/** Rounded-fin finned-base scale (production 1.00; 0.55 is the generic scale, i.e. no effect). */
	static final double[] ROUNDED_K = { 0.55, 0.775, 1.00, 1.25 };
	/** Fin-can sleeve scale (production 1.35; 0.55 is the generic scale). */
	static final double[] SLEEVE_K = { 0.55, 0.95, 1.35, 1.75 };
	/** Multiplier on the rounded-fin ramp level 0.95 and boost 1.15 (production 1; 0 removes the ramp). */
	static final double[] ROUNDED_RAMP_SCALE = { 0.0, 0.5, 1.0, 1.3 };
	/** Laminar-run haircut coefficient (production 0.6; 0 is fully turbulent). */
	static final double[] HAIRCUT = { 0.0, 0.6, 1.2 };

	/** One configuration: a name, its numeric parameters (NaN for switch configurations) and how to apply it. */
	record Config(String name, double sub, double rounded, double sleeve, double ramp, double haircut, Runnable apply) {
	}

	static List<Config> configs() {
		List<Config> out = new ArrayList<>();
		// The corpus-sized constants at the values they were sized to (production until 2026-11).
		out.add(new Config("corpusConstants", AblationConfig.DEFAULT_SUBSONIC_FINNED_BASE_LEVEL,
				AblationConfig.DEFAULT_ROUNDED_FINNED_BASE_K, AblationConfig.DEFAULT_FIN_CAN_SLEEVE_BASE_K, 1.0,
				AblationConfig.DEFAULT_LAMINAR_HAIRCUT_COEFFICIENT, CorpusCrossValidationCampaignTest::enableCorpusConstants));
		// Named switch configurations: the model without them (production since 2026-11) and the
		// external-source alternatives on top of it.
		out.add(new Config("external:noCorpusConstants", Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
				CorpusCrossValidationCampaignTest::removeCorpusConstants));
		out.add(new Config("external:noCorpusConstants+forebodyViscousBase", Double.NaN, Double.NaN, Double.NaN,
				Double.NaN, Double.NaN, () -> {
					removeCorpusConstants();
					AblationConfig.forebodyViscousBaseDrag = true;
				}));
		out.add(new Config("external:noCorpusConstants+trailingEdgeBase", Double.NaN, Double.NaN, Double.NaN,
				Double.NaN, Double.NaN, () -> {
					removeCorpusConstants();
					AblationConfig.finnedBaseTrailingEdgeLaw = true;
				}));
		out.add(new Config("external:noCorpusConstants+forebodyViscousBase+trailingEdgeBase", Double.NaN, Double.NaN,
				Double.NaN, Double.NaN, Double.NaN, () -> {
					removeCorpusConstants();
					AblationConfig.forebodyViscousBaseDrag = true;
					AblationConfig.finnedBaseTrailingEdgeLaw = true;
				}));
		// Numeric grid with the switches on.
		for (double sub : SUBSONIC_LEVEL) {
			for (double rounded : ROUNDED_K) {
				for (double sleeve : SLEEVE_K) {
					for (double ramp : ROUNDED_RAMP_SCALE) {
						for (double haircut : HAIRCUT) {
							String name = String.format(Locale.ROOT, "grid:sub=%.3f,rounded=%.3f,sleeve=%.3f,ramp=%.2f,haircut=%.2f",
									sub, rounded, sleeve, ramp, haircut);
							out.add(new Config(name, sub, rounded, sleeve, ramp, haircut, () -> {
								enableCorpusConstants();
								AblationConfig.subsonicFinnedBaseLevel = sub;
								AblationConfig.roundedFinnedBaseK = rounded;
								AblationConfig.finCanSleeveBaseK = sleeve;
								AblationConfig.roundedFinRampLevel = ramp * AblationConfig.DEFAULT_ROUNDED_FIN_RAMP_LEVEL;
								AblationConfig.roundedFinLowSubsonicBoost = ramp
										* AblationConfig.DEFAULT_ROUNDED_FIN_LOW_SUBSONIC_BOOST;
								AblationConfig.laminarHaircutCoefficient = haircut;
							}));
						}
					}
				}
			}
		}
		return out;
	}

	/** Switches every corpus-sized constant on (their values are set by the numeric knobs). */
	static void enableCorpusConstants() {
		AblationConfig.finnedBaseSubsonicAugmentation = true;
		AblationConfig.finnedBaseRoundedFinScale = true;
		AblationConfig.finnedBaseRoundedFinRamp = true;
		AblationConfig.finnedBaseSleeveScale = true;
		AblationConfig.finnedBaseFinCountSaturation = true;
		AblationConfig.laminarRunHaircut = true;
	}

	/** Every corpus-sized constant switched to its underlying law (the production defaults since 2026-11). */
	static void removeCorpusConstants() {
		AblationConfig.finnedBaseSubsonicAugmentation = false;
		AblationConfig.finnedBaseRoundedFinScale = false;
		AblationConfig.finnedBaseRoundedFinRamp = false;
		AblationConfig.finnedBaseSleeveScale = false;
		AblationConfig.finnedBaseFinCountSaturation = false;
		AblationConfig.laminarRunHaircut = false;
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
	void predictionMatrix() throws Exception {
		File meta = TestRepo.require(RASAeroPublishedComparisonTest.METADATA);
		assumeTrue(TestRepo.find("simvreal/RasAero Sims") != null, "validation data not present");
		List<RASAeroPublishedComparisonTest.Flight> flights = new ArrayList<>();
		List<File> inputs = new ArrayList<>();
		for (RASAeroPublishedComparisonTest.Flight f : RASAeroPublishedComparisonTest.readMetadata(meta)) {
			File input = f.input().isBlank() ? null : TestRepo.find(f.input());
			if (input == null || f.name().startsWith("MESOS")) {
				continue; // no input, or the two-stage MESOS flight (minutes per run; reported separately)
			}
			flights.add(f);
			inputs.add(input);
		}
		List<Config> configs = configs();
		int limit = Campaign.envInt("CV_MAX_CONFIGS", configs.size()); // smoke runs
		configs = configs.subList(0, Math.min(limit, configs.size()));
		long t0 = System.nanoTime();
		int done = 0;
		try (PrintWriter w = Campaign.writer("crossval-" + Campaign.shardTag() + ".tsv")) {
			w.println("config\tsub\trounded\tsleeve\tramp\thaircut\tflight\tset\trecord\treal_ft\tcompared_ft\terr_pct\tstatus");
			for (int c = 0; c < configs.size(); c++) {
				if (!Campaign.inShard(c)) {
					continue;
				}
				Config cfg = configs.get(c);
				AblationConfig.reset();
				cfg.apply().run();
				List<RASAeroPublishedComparisonTest.Flown> flown = Campaign.parallel("cv" + c, flights.size(),
						i -> RASAeroPublishedComparisonTest.fly(inputs.get(i), flights.get(i).baro(), 300_000));
				AblationConfig.reset();
				for (int i = 0; i < flights.size(); i++) {
					RASAeroPublishedComparisonTest.Flight f = flights.get(i);
					RASAeroPublishedComparisonTest.Flown r = flown.get(i);
					double err = r.error == null ? 100.0 * (r.comparedFt - f.realFt()) / f.realFt() : Double.NaN;
					String status = r.error != null ? "ERROR " + r.error : r.terminal.isEmpty() ? "ok" : r.terminal;
					w.printf(Locale.ROOT, "%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%.0f\t%.1f\t%.4f\t%s%n", cfg.name(),
							num(cfg.sub()), num(cfg.rounded()), num(cfg.sleeve()), num(cfg.ramp()), num(cfg.haircut()),
							f.name(), f.set(), f.record(), f.realFt(), r.comparedFt, err,
							status.replace('\t', ' ').replace('\n', ' '));
				}
				w.flush();
				done++;
				System.out.println(Campaign.fmt("crossval %s: config %d/%d (%s), %.0f s", Campaign.shardTag(), c + 1,
						configs.size(), cfg.name(), (System.nanoTime() - t0) * 1e-9));
			}
		}
		System.out.println(Campaign.fmt("crossval %s: %d configs x %d flights, %.0f s", Campaign.shardTag(), done,
				flights.size(), (System.nanoTime() - t0) * 1e-9));
	}

	private static String num(double v) {
		return Double.isNaN(v) ? "" : String.format(Locale.ROOT, "%.4f", v);
	}
}
