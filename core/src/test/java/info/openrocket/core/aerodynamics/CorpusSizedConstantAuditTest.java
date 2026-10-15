package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceLock;

import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.file.rasaero.RASAeroMotorsLoader;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.simulation.FlightData;
import info.openrocket.core.simulation.FlightEvent;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestLog;

/**
 * Diagnostic (no gates): the SimVReal corpus and the subsonic total drag of the parity rockets under
 * each switch of the corpus-sized-constant audit ({@link AblationConfig}, 2026-10), one switch at a
 * time and combined. Each flight is scored exactly as {@link SimVRealBenchmarkTest#testSimVRealBenchmark}
 * scores it (barometric records as standard-atmosphere altimeter readings). The table is also written
 * to build/corpus-constant-audit.txt. Environment variable AUDIT_CONFIGS (comma-separated names)
 * restricts the run.
 */
@ResourceLock("AERO_CPU_HEAVY")
@Tag("diagnostic")
public class CorpusSizedConstantAuditTest extends BaseTestCase {

	private static final String SIMVREAL_DIR = "simvreal/RasAero Sims";

	/** A named configuration: the switches it turns away from production. */
	private record Config(String name, Runnable apply) {
	}

	private static List<Config> configs() {
		List<Config> c = new ArrayList<>();
		c.add(new Config("baseline", () -> {
		}));
		c.add(new Config("noSubsonicFinnedBase", () -> AblationConfig.finnedBaseSubsonicAugmentation = false));
		c.add(new Config("noRoundedScale", () -> AblationConfig.finnedBaseRoundedFinScale = false));
		c.add(new Config("noRoundedRamp", () -> AblationConfig.finnedBaseRoundedFinRamp = false));
		c.add(new Config("noFourFinRamp", () -> AblationConfig.finnedBaseFourFinRamp = false));
		c.add(new Config("noSleeveScale", () -> AblationConfig.finnedBaseSleeveScale = false));
		c.add(new Config("linearFinCount", () -> AblationConfig.finnedBaseFinCountSaturation = false));
		c.add(new Config("noLaminarHaircut", () -> AblationConfig.laminarRunHaircut = false));
		c.add(new Config("smoothZeroRoughness", () -> AblationConfig.rasaeroSmoothAsOptimumPaint = false));
		c.add(new Config("subsonicSet", () -> {
			AblationConfig.finnedBaseSubsonicAugmentation = false;
			AblationConfig.finnedBaseRoundedFinScale = false;
			AblationConfig.finnedBaseRoundedFinRamp = false;
			AblationConfig.finnedBaseFourFinRamp = false;
			AblationConfig.laminarRunHaircut = false;
			AblationConfig.rasaeroSmoothAsOptimumPaint = false;
		}));
		c.add(new Config("roughFourFin", () -> {
			AblationConfig.finnedBaseFourFinRamp = false;
			AblationConfig.rasaeroSmoothAsOptimumPaint = false;
		}));
		c.add(new Config("roughFourFinTurb", () -> {
			AblationConfig.finnedBaseFourFinRamp = false;
			AblationConfig.rasaeroSmoothAsOptimumPaint = false;
			AblationConfig.laminarRunHaircut = false;
		}));
		c.add(new Config("finnedBaseSet", () -> {
			AblationConfig.finnedBaseSubsonicAugmentation = false;
			AblationConfig.finnedBaseRoundedFinScale = false;
			AblationConfig.finnedBaseRoundedFinRamp = false;
			AblationConfig.finnedBaseFourFinRamp = false;
		}));
		c.add(new Config("finnedBaseRough", () -> {
			AblationConfig.finnedBaseSubsonicAugmentation = false;
			AblationConfig.finnedBaseRoundedFinScale = false;
			AblationConfig.finnedBaseRoundedFinRamp = false;
			AblationConfig.finnedBaseFourFinRamp = false;
			AblationConfig.rasaeroSmoothAsOptimumPaint = false;
		}));
		c.add(new Config("roundedOnlyRough", () -> {
			AblationConfig.finnedBaseRoundedFinScale = false;
			AblationConfig.finnedBaseRoundedFinRamp = false;
			AblationConfig.finnedBaseFourFinRamp = false;
			AblationConfig.rasaeroSmoothAsOptimumPaint = false;
		}));
		c.add(new Config("allRemoved", () -> {
			AblationConfig.finnedBaseSubsonicAugmentation = false;
			AblationConfig.finnedBaseRoundedFinScale = false;
			AblationConfig.finnedBaseRoundedFinRamp = false;
			AblationConfig.finnedBaseFourFinRamp = false;
			AblationConfig.finnedBaseSleeveScale = false;
			AblationConfig.finnedBaseFinCountSaturation = false;
			AblationConfig.laminarRunHaircut = false;
			AblationConfig.rasaeroSmoothAsOptimumPaint = false;
		}));
		String only = System.getenv("AUDIT_CONFIGS");
		if (only != null && !only.isBlank()) {
			List<String> names = List.of(only.split(","));
			c.removeIf(x -> !x.name().equals("baseline") && !names.contains(x.name()));
		}
		return c;
	}

	@BeforeAll
	static void setup() {
		SimVRealBenchmarkTest.setup();
	}

	@AfterAll
	static void tearDown() {
		AblationConfig.reset();
		RASAeroMotorsLoader.clearAllMotors();
	}

	@Test
	void corpusAndSubsonicDragPerSwitch() throws Exception {
		File dir = SimVRealBenchmarkTest.resolveRepoFile(SIMVREAL_DIR);
		assumeTrue(dir != null, "SimVReal directory not found.");
		List<SimVRealBenchmarkTest.ValidationCase> cases = SimVRealBenchmarkTest.getValidationCases();
		StringBuilder out = new StringBuilder();
		Map<String, Map<String, Double>> errors = new LinkedHashMap<>();
		Map<String, double[]> parity = new LinkedHashMap<>();
		List<String> parityRockets = SubsonicParityCases.allRocketNames();
		for (Config cfg : configs()) {
			AblationConfig.reset();
			cfg.apply().run();
			long t0 = System.nanoTime();
			Map<String, Double> signed = runCorpus(dir, cases);
			AblationConfig.reset();
			errors.put(cfg.name(), signed);
			String line = summary(cfg.name(), signed);
			System.out.printf(Locale.ROOT, "[audit] %.0f s %s", (System.nanoTime() - t0) * 1e-9, line);
			out.append(line);
		}
		// The parity rockets need a motor database binding (as SubsonicUpstreamParityTest has); the
		// corpus runs above keep the injector of SimVRealBenchmarkTest.
		SubsonicUpstreamParityTest.setup();
		for (Config cfg : configs()) {
			AblationConfig.reset();
			cfg.apply().run();
			double[] cd = new double[parityRockets.size() * 2];
			for (int i = 0; i < parityRockets.size(); i++) {
				Rocket rocket = SubsonicParityCases.loadRocket(parityRockets.get(i));
				cd[2 * i] = totalCd(rocket, 0.3);
				cd[2 * i + 1] = totalCd(rocket, 0.8);
			}
			AblationConfig.reset();
			parity.put(cfg.name(), cd);
		}

		out.append("\nPer-flight signed error (%), measured basis\n");
		out.append(String.format(Locale.ROOT, "%-30s", "Rocket"));
		for (String name : errors.keySet()) {
			out.append(String.format(Locale.ROOT, " %10s", abbreviate(name)));
		}
		out.append('\n');
		for (SimVRealBenchmarkTest.ValidationCase vc : cases) {
			out.append(String.format(Locale.ROOT, "%-30s", vc.rocketName + " (" + vc.dataSource + ")"));
			for (Map<String, Double> m : errors.values()) {
				Double e = m.get(vc.rocketName);
				out.append(e == null ? String.format(Locale.ROOT, " %10s", "n/a")
						: String.format(Locale.ROOT, " %+10.2f", e));
			}
			out.append('\n');
		}

		out.append("\nSubsonic total CD (alpha 0) relative to baseline, % (M 0.3 / M 0.8)\n");
		double[] base = parity.get("baseline");
		for (int i = 0; i < parityRockets.size(); i++) {
			out.append(String.format(Locale.ROOT, "%-40s", parityRockets.get(i)));
			for (Map.Entry<String, double[]> e : parity.entrySet()) {
				if (e.getKey().equals("baseline")) {
					out.append(String.format(Locale.ROOT, " %7.4f/%7.4f", base[2 * i], base[2 * i + 1]));
				} else {
					out.append(String.format(Locale.ROOT, " %+6.1f/%+6.1f",
							100 * (e.getValue()[2 * i] / base[2 * i] - 1),
							100 * (e.getValue()[2 * i + 1] / base[2 * i + 1] - 1)));
				}
			}
			out.append('\n');
		}
		TestLog.println(out);
		Path file = Path.of("build", "corpus-constant-audit.txt");
		Files.writeString(file, out.toString(), StandardCharsets.UTF_8);
	}

	private static String abbreviate(String s) {
		return s.length() <= 10 ? s : s.substring(0, 10);
	}

	private static double totalCd(Rocket rocket, double mach) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(mach);
		conditions.setAOA(0);
		return new BarrowmanCalculator().getAerodynamicForces(config, conditions, new WarningSet()).getCD();
	}

	private static Map<String, Double> runCorpus(File dir, List<SimVRealBenchmarkTest.ValidationCase> cases)
			throws Exception {
		ExecutorService pool = Executors.newFixedThreadPool(Math.min(8, Runtime.getRuntime().availableProcessors()));
		try {
			List<Future<Double>> futures = new ArrayList<>();
			for (SimVRealBenchmarkTest.ValidationCase vc : cases) {
				futures.add(pool.submit(() -> fly(dir, vc)));
			}
			Map<String, Double> signed = new LinkedHashMap<>();
			for (int i = 0; i < cases.size(); i++) {
				signed.put(cases.get(i).rocketName, futures.get(i).get());
			}
			return signed;
		} finally {
			pool.shutdown();
		}
	}

	private static double fly(File dir, SimVRealBenchmarkTest.ValidationCase vc) throws Exception {
		OpenRocketDocument doc = new GeneralRocketLoader(new File(dir, vc.cdx1File)).load();
		Simulation sim = doc.getSimulations().get(0);
		sim.getOptions().setTimeStep(0.05);
		sim.getOptions().setMaximumStepAngle(Math.toRadians(3));
		sim.getOptions().setMaxSimulationTime(2400);
		sim.getOptions().setRandomSeed(SimVRealBenchmarkTest.BENCHMARK_RANDOM_SEED);
		sim.simulate();
		FlightData data = sim.getSimulatedData();
		for (int b = 0; b < data.getBranchCount(); b++) {
			if (data.getBranch(b).getFirstEvent(FlightEvent.Type.SIM_ABORT) != null) {
				return Double.NaN;
			}
		}
		double apogee = vc.dataSource.equals("Baro")
				? SimVRealBenchmarkTest.baroIndicatedApogee(sim.getOptions(), data.getMaxAltitude())
				: data.getMaxAltitude();
		return 100.0 * (apogee * 3.28084 - vc.realAltitudeFt) / vc.realAltitudeFt;
	}

	private static String summary(String name, Map<String, Double> signed) {
		double sum = 0;
		int n = 0, w10 = 0, w5 = 0;
		for (double e : signed.values()) {
			sum += Math.abs(e);
			n++;
			if (Math.abs(e) < 10) {
				w10++;
			}
			if (Math.abs(e) < 5) {
				w5++;
			}
		}
		double[] split = splits(signed);
		return String.format(Locale.ROOT,
				"%-22s MAE %5.2f%%  within10 %5.1f%%  within5 %5.1f%%  | alpha train %5.2f (%+5.2f) held %5.2f (%+5.2f)"
						+ " | dev-lock %5.2f (%+5.2f) holdout %5.2f (%+5.2f)%n",
				name, sum / n, 100.0 * w10 / n, 100.0 * w5 / n, split[0], split[1], split[2], split[3], split[4],
				split[5], split[6], split[7]);
	}

	/** MAE and mean of the alphabetical train / held-out and dev-lock / holdout splits (as printSplits). */
	private static double[] splits(Map<String, Double> signed) {
		List<String> names = new ArrayList<>(signed.keySet());
		java.util.Collections.sort(names);
		java.util.Set<String> train = new java.util.HashSet<>(names.subList(0, names.size() / 2));
		double[] sum = new double[4], mean = new double[4];
		int[] n = new int[4];
		for (Map.Entry<String, Double> e : signed.entrySet()) {
			int a = train.contains(e.getKey()) ? 0 : 1;
			int d = SimVRealBenchmarkTest.DEVELOPMENT_LOCK.contains(e.getKey()) ? 2 : 3;
			for (int i : new int[] { a, d }) {
				sum[i] += Math.abs(e.getValue());
				mean[i] += e.getValue();
				n[i]++;
			}
		}
		double[] r = new double[8];
		for (int i = 0; i < 4; i++) {
			r[2 * i] = sum[i] / n[i];
			r[2 * i + 1] = mean[i] / n[i];
		}
		return r;
	}
}
