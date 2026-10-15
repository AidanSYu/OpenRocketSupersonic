package info.openrocket.core.aerodynamics;

import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.SplittableRandom;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import info.openrocket.core.campaign.Campaign;
import info.openrocket.core.masscalc.RigidBody;
import info.openrocket.core.simulation.SimulationOptions;
import info.openrocket.core.simulation.SimulationStatus;
import info.openrocket.core.simulation.listeners.AbstractSimulationListener;
import info.openrocket.core.simulation.perf.PerfCorpus;
import info.openrocket.core.util.TestRepo;

/**
 * Campaign 3: Monte Carlo over the launch inputs of every SimVReal corpus flight, to separate
 * model bias from input noise. A flight whose apogee error is many input-sigmas out is a model
 * problem; one inside the envelope says nothing about the model.
 * <p>
 * Dispersions (assumptions, 1 sigma unless stated): motor impulse 2 % (thrust scaled, burn time
 * kept; commercial APCP lot-to-lot scatter), lift-off mass 1 %, rod angle 1 deg about the file's
 * value, rod direction uniform, wind speed max(1 m/s, 30 % of the file's average), wind direction
 * uniform. Aerodynamics are not dispersed: they are what is being tested.
 * <p>
 * Besides the all-factor runs, each factor is also dispersed alone (a quarter as many runs) to
 * show which input dominates each flight's scatter. Output: {@code montecarlo-<shard>.tsv}.
 * CAMPAIGN_MC_N sets the all-factor run count per flight (default 200).
 */
@Tag("campaign")
public class CorpusMonteCarloCampaignTest {

	static final String[] MODES = { "all", "thrust", "mass", "wind", "rod" };

	@BeforeAll
	static void setup() throws Exception {
		Campaign.requireEnabled();
		PerfCorpus.init();
	}

	/** Scales thrust and total mass properties by fixed factors for one run. */
	static final class Dispersion extends AbstractSimulationListener {
		final double thrustScale, massScale;

		Dispersion(double thrustScale, double massScale) {
			this.thrustScale = thrustScale;
			this.massScale = massScale;
		}

		@Override
		public double postSimpleThrustCalculation(SimulationStatus status, double thrust) {
			return thrust * thrustScale;
		}

		@Override
		public RigidBody postMassCalculation(SimulationStatus status, RigidBody body) {
			if (massScale == 1.0) {
				return body;
			}
			return new RigidBody(body.getCM().setWeight(body.getMass() * massScale), body.getIxx() * massScale,
					body.getIyy() * massScale, body.getIzz() * massScale);
		}
	}

	record Task(int flight, String mode, int run) {
	}

	/** Apogee in feet (as a baro altimeter would read it for a Baro record), or NaN if the flight failed. */
	static double fly(PerfCorpus.FlightCase fc, Task t, boolean baro) {
		try {
			PerfCorpus.Prepared p = fc.prepare();
			double thrust = 1, mass = 1;
			if (t.run >= 0) {
				SplittableRandom r = new SplittableRandom(0x5eedL * 1_000_003L + t.flight * 7919L
						+ Arrays.asList(MODES).indexOf(t.mode) * 104_729L + t.run);
				SimulationOptions o = p.simulation.getOptions();
				boolean all = t.mode.equals("all");
				if (all || t.mode.equals("thrust")) {
					thrust = 1 + 0.02 * r.nextGaussian();
				}
				if (all || t.mode.equals("mass")) {
					mass = 1 + 0.01 * r.nextGaussian();
				}
				if (all || t.mode.equals("wind")) {
					double w = o.getAverageWindModel().getAverage();
					o.setWindSpeedAverage(Math.max(0, w + Math.max(1.0, 0.3 * w) * r.nextGaussian()));
					o.setWindDirection(2 * Math.PI * r.nextDouble());
				}
				if (all || t.mode.equals("rod")) {
					o.setLaunchRodAngle(Math.abs(o.getLaunchRodAngle() + Math.toRadians(1) * r.nextGaussian()));
					o.setLaunchRodDirection(2 * Math.PI * r.nextDouble());
				}
			}
			p.simulation.simulate(new Dispersion(thrust, mass));
			double apogee = p.simulation.getSimulatedData().getMaxAltitude();
			// a barometric record is compared as the reading of a standard-atmosphere altimeter
			if (baro) {
				apogee = SimVRealBenchmarkTest.baroIndicatedApogee(p.simulation.getOptions(), apogee);
			}
			return apogee * 3.28084;
		} catch (Throwable e) {
			return Double.NaN;
		}
	}

	@Test
	void corpusMonteCarlo() throws Exception {
		int n = Campaign.envInt("CAMPAIGN_MC_N", 200);
		TestRepo.assumeValidationData();
		List<SimVRealBenchmarkTest.ValidationCase> cases = SimVRealBenchmarkTest.getValidationCases();
		List<PerfCorpus.FlightCase> flights = new ArrayList<>();
		for (SimVRealBenchmarkTest.ValidationCase vc : cases) {
			flights.add(PerfCorpus.find("simvreal/" + vc.cdx1File));
		}
		List<Task> tasks = new ArrayList<>();
		for (int f = 0; f < flights.size(); f++) {
			if (!Campaign.inShard(f)) {
				continue;
			}
			tasks.add(new Task(f, "nominal", -1));
			for (String mode : MODES) {
				int runs = mode.equals("all") ? n : Math.max(8, n / 4);
				for (int k = 0; k < runs; k++) {
					tasks.add(new Task(f, mode, k));
				}
			}
		}
		long t0 = System.nanoTime();
		List<Double> apogees = Campaign.parallel("montecarlo", tasks.size(),
				i -> fly(flights.get(tasks.get(i).flight), tasks.get(i),
						cases.get(tasks.get(i).flight).dataSource.equals("Baro")));
		double wall = (System.nanoTime() - t0) * 1e-9;

		Map<String, List<Double>> by = new HashMap<>();
		for (int i = 0; i < tasks.size(); i++) {
			by.computeIfAbsent(tasks.get(i).flight + "|" + tasks.get(i).mode, k -> new ArrayList<>()).add(apogees.get(i));
		}
		try (PrintWriter w = Campaign.writer("montecarlo-" + Campaign.shardTag() + ".tsv")) {
			w.println("flight\treal_ft\trasaero_ft\tnominal_ft\terr_nom_pct\tmc_mean_ft\tmc_sd_ft\tsd_pct\tp05_ft\tp95_ft"
					+ "\tz_real\tsd_thrust_pct\tsd_mass_pct\tsd_wind_pct\tsd_rod_pct\tfailed");
			for (int f = 0; f < flights.size(); f++) {
				if (!by.containsKey(f + "|nominal")) {
					continue;
				}
				SimVRealBenchmarkTest.ValidationCase vc = cases.get(f);
				double nom = by.get(f + "|nominal").get(0);
				double[] all = finite(by.get(f + "|all"));
				int failed = by.get(f + "|all").size() - all.length;
				double mean = mean(all), sd = sd(all);
				Arrays.sort(all);
				StringBuilder parts = new StringBuilder();
				for (String mode : new String[] { "thrust", "mass", "wind", "rod" }) {
					parts.append(Campaign.fmt("\t%.2f", 100 * sd(finite(by.get(f + "|" + mode))) / nom));
				}
				w.println(Campaign.fmt("%s\t%.0f\t%.0f\t%.0f\t%+.2f\t%.0f\t%.0f\t%.2f\t%.0f\t%.0f\t%+.2f%s\t%d",
						vc.rocketName, vc.realAltitudeFt, vc.rasAeroAltitudeFt, nom,
						100 * (nom - vc.realAltitudeFt) / vc.realAltitudeFt, mean, sd, 100 * sd / nom,
						quantile(all, 0.05), quantile(all, 0.95), (vc.realAltitudeFt - mean) / sd, parts, failed));
			}
		}
		System.out.println(Campaign.fmt("montecarlo %s: flights=%d sims=%d wall=%.0fs cpu=%.0fs", Campaign.shardTag(),
				by.size() / (MODES.length + 1), tasks.size(), wall, Campaign.taskCpuSeconds()));
	}

	static double[] finite(List<Double> v) {
		return v.stream().mapToDouble(Double::doubleValue).filter(Double::isFinite).toArray();
	}

	static double mean(double[] v) {
		double s = 0;
		for (double x : v) {
			s += x;
		}
		return v.length == 0 ? Double.NaN : s / v.length;
	}

	static double sd(double[] v) {
		double m = mean(v), s = 0;
		for (double x : v) {
			s += (x - m) * (x - m);
		}
		return v.length < 2 ? Double.NaN : Math.sqrt(s / (v.length - 1));
	}

	static double quantile(double[] sorted, double q) {
		if (sorted.length == 0) {
			return Double.NaN;
		}
		return sorted[(int) Math.min(sorted.length - 1, Math.round(q * (sorted.length - 1)))];
	}
}
