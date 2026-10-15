package info.openrocket.core.campaign;

import java.io.File;
import java.io.InputStream;
import java.io.PrintWriter;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import com.google.inject.AbstractModule;
import com.google.inject.Guice;
import com.google.inject.Injector;
import com.google.inject.Module;
import com.google.inject.util.Modules;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.database.motor.MotorDatabase;
import info.openrocket.core.database.motor.ThrustCurveMotorSQLiteDatabase;
import info.openrocket.core.database.motor.ThrustCurveMotorSetDatabase;
import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.file.motor.RASPMotorLoader;
import info.openrocket.core.logging.Warning;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.FlightConfigurationId;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.simulation.FlightData;
import info.openrocket.core.simulation.FlightDataBranch;
import info.openrocket.core.simulation.FlightDataType;
import info.openrocket.core.simulation.FlightEvent;
import info.openrocket.core.startup.Application;

/**
 * Campaign 2: every bundled example .ork and every corpus file (.ork / .CDX1) simulated to
 * completion; key outputs tabulated so the same harness can be run on upstream
 * {@code unstable} for an A/B comparison.
 * <p>
 * This file and {@link Campaign} compile unchanged against upstream (they use only APIs both
 * trees share), so the comparison runs the same code path on both sides. Set FLIGHT_TREE to
 * label the output ({@code flights-<tree>-<shard>.tsv}). Each simulation runs twice and the
 * apogees must agree bitwise (determinism).
 * <p>
 * Motors: .ork phases use the bundled motor database (as the application does); the CDX1
 * phase uses a database holding only the corpus engine files (simvreal/rasp.eng,
 * TwoToTango/ttt_motors.eng, the MESOS .eng files), so both trees bind identical curves.
 */
@Tag("campaign")
public class FlightCampaignTest {

	static final int SEED = 20260813;

	static final class Case {
		final String set;
		final File file;
		final int simIndex;
		final boolean cdx;

		Case(String set, File file, int simIndex, boolean cdx) {
			this.set = set;
			this.file = file;
			this.simIndex = simIndex;
			this.cdx = cdx;
		}
	}

	static final class Out {
		Case c;
		String simName = "", status = "OK", error = "";
		double apogee = Double.NaN, maxVel = Double.NaN, maxMach = Double.NaN, tApogee = Double.NaN,
				railStab = Double.NaN, railVel = Double.NaN, flightTime = Double.NaN, apogee2 = Double.NaN;
		int branches, highWarnings, warnings;
		boolean groundHit;
		double seconds;
		String warningText = "";
	}

	static File root() {
		return Campaign.repoRoot().toFile();
	}

	static List<File> list(String dir, String... exts) {
		File d = Campaign.repoFile(dir);
		File[] fs = d.listFiles();
		List<File> out = new ArrayList<>();
		if (fs == null) {
			return out;
		}
		Arrays.sort(fs);
		for (File f : fs) {
			String n = f.getName().toLowerCase();
			if (n.startsWith("_")) {
				continue;
			}
			for (String e : exts) {
				if (n.endsWith(e)) {
					out.add(f);
				}
			}
		}
		return out;
	}

	static void install(ThrustCurveMotorSetDatabase db) {
		Module app = new ServicesForTesting();
		Module plugin = new PluginModule();
		Module over = new AbstractModule() {
			@Override
			protected void configure() {
				bind(ThrustCurveMotorSetDatabase.class).toInstance(db);
				bind(MotorDatabase.class).toInstance(db);
			}
		};
		Injector injector = Guice.createInjector(Modules.override(app).with(over), plugin);
		Application.setInjector(injector);
	}

	static ThrustCurveMotorSetDatabase bundledDb() throws Exception {
		Path db = root().toPath().resolve("core/src/main/resources/datafiles/thrustcurves/initial_motors.db");
		Path tmp = Files.createTempFile("campaign-motors", ".db");
		Files.copy(db, tmp, StandardCopyOption.REPLACE_EXISTING);
		ThrustCurveMotorSetDatabase out = new ThrustCurveMotorSetDatabase();
		for (ThrustCurveMotor m : ThrustCurveMotorSQLiteDatabase.readDatabase(tmp.toFile())) {
			out.addMotor(m);
		}
		return out;
	}

	static ThrustCurveMotorSetDatabase corpusDb() throws Exception {
		ThrustCurveMotorSetDatabase out = new ThrustCurveMotorSetDatabase();
		List<File> engs = new ArrayList<>();
		engs.add(Campaign.repoFile("simvreal/rasp.eng"));
		engs.addAll(list("simvreal/TwoToTango", ".eng"));
		engs.addAll(list("simvreal/Docs/Mesos", ".eng"));
		for (File f : engs) {
			if (!f.exists()) {
				continue;
			}
			try (InputStream is = Files.newInputStream(f.toPath())) {
				for (ThrustCurveMotor.Builder b : new RASPMotorLoader().load(is, f.getName())) {
					try {
						out.addMotor(b.build());
					} catch (Exception ignored) {
					}
				}
			}
		}
		return out;
	}

	static int simCount(File f) {
		try {
			OpenRocketDocument doc = new GeneralRocketLoader(f).load();
			return Math.max(1, doc.getSimulations().size());
		} catch (Exception e) {
			return 1;
		}
	}

	static Out run(Case c) {
		Out o = new Out();
		o.c = c;
		long t0 = System.nanoTime();
		try {
			simulateOnce(c, o, true);
			double[] r2 = simulateOnce(c, new Out(), false);
			o.apogee2 = r2[0];
		} catch (Throwable t) {
			o.status = "EXCEPTION";
			o.error = t.getClass().getSimpleName() + ": " + String.valueOf(t.getMessage()).replaceAll("\\s+", " ");
		}
		o.seconds = (System.nanoTime() - t0) * 1e-9;
		return o;
	}

	/** @return {apogee} */
	static double[] simulateOnce(Case c, Out o, boolean record) throws Exception {
		OpenRocketDocument doc = new GeneralRocketLoader(c.file).load();
		Rocket rocket = doc.getRocket();
		List<Simulation> sims = doc.getSimulations();
		Simulation sim;
		if (sims.isEmpty() || c.simIndex >= sims.size()) {
			for (FlightConfigurationId id : rocket.getIds()) {
				if (id != null && rocket.getFlightConfiguration(id).hasMotors()) {
					rocket.setSelectedConfiguration(id);
					break;
				}
			}
			sim = new Simulation(doc, rocket);
			sim.setFlightConfigurationId(rocket.getSelectedConfiguration().getFlightConfigurationID());
			doc.addSimulation(sim);
		} else {
			sim = sims.get(c.simIndex);
		}
		o.simName = sim.getName();
		sim.getOptions().setRandomSeed(SEED);
		if (c.cdx) {
			// Settings of SimVRealBenchmarkTest, so results are comparable with the corpus gate.
			sim.getOptions().setTimeStep(0.05);
			sim.getOptions().setMaximumStepAngle(Math.toRadians(3));
			sim.getOptions().setMaxSimulationTime(2400);
		} else if (c.set.equals("sounding")) {
			sim.getOptions().setMaxSimulationTime(1500);
		}
		final Throwable[] err = new Throwable[1];
		Thread t = new Thread(() -> {
			long c0 = Campaign.threadCpuNanos();
			try {
				sim.simulate();
			} catch (Throwable th) {
				err[0] = th;
			} finally {
				Campaign.addCpuNanos(Campaign.threadCpuNanos() - c0);
			}
		});
		t.setDaemon(true);
		t.start();
		t.join(Campaign.envLong("FLIGHT_TIMEOUT_MS", 900_000));
		if (t.isAlive()) {
			t.interrupt();
			o.status = "TIMEOUT";
			return new double[] { Double.NaN };
		}
		if (err[0] != null) {
			o.status = "EXCEPTION";
			o.error = err[0].getClass().getSimpleName() + ": "
					+ String.valueOf(err[0].getMessage()).replaceAll("\\s+", " ");
		}
		FlightData d = sim.getSimulatedData();
		if (d == null || d.getBranchCount() == 0) {
			if (o.status.equals("OK")) {
				o.status = "NODATA";
			}
			return new double[] { Double.NaN };
		}
		o.apogee = d.getMaxAltitude();
		o.maxVel = d.getMaxVelocity();
		o.maxMach = d.getMaxMachNumber();
		o.tApogee = d.getTimeToApogee();
		o.flightTime = d.getFlightTime();
		o.railVel = d.getLaunchRodVelocity();
		o.branches = d.getBranchCount();
		FlightDataBranch b0 = d.getBranch(0);
		o.groundHit = b0.getLastEvent(FlightEvent.Type.GROUND_HIT) != null;
		for (int i = 0; i < d.getBranchCount(); i++) {
			if (d.getBranch(i).getFirstEvent(FlightEvent.Type.SIM_ABORT) != null && o.status.equals("OK")) {
				FlightEvent ab = d.getBranch(i).getFirstEvent(FlightEvent.Type.SIM_ABORT);
				o.status = "ABORT";
				o.error = "branch " + i + " @" + Campaign.fmt("%.2f", ab.getTime()) + "s " + ab.getData();
			}
		}
		FlightEvent rod = b0.getFirstEvent(FlightEvent.Type.LAUNCHROD);
		if (rod != null) {
			List<Double> time = b0.get(FlightDataType.TYPE_TIME);
			List<Double> stab = b0.get(FlightDataType.TYPE_STABILITY);
			if (time != null && stab != null) {
				for (int i = 0; i < time.size() && i < stab.size(); i++) {
					if (time.get(i) >= rod.getTime()) {
						o.railStab = stab.get(i) == null ? Double.NaN : stab.get(i);
						break;
					}
				}
			}
		}
		WarningSet ws = sim.getSimulatedWarnings();
		if (ws != null) {
			StringBuilder sb = new StringBuilder();
			for (Warning w : ws) {
				o.warnings++;
				if (w.getPriority() != null && w.getPriority().name().equals("HIGH")) {
					o.highWarnings++;
				}
				if (sb.length() < 300) {
					sb.append(w.toString().replaceAll("\\s+", " ")).append(" | ");
				}
			}
			o.warningText = sb.toString();
		}
		return new double[] { o.apogee };
	}

	@Test
	void flights() throws Exception {
		Campaign.requireEnabled();
		String tree = Campaign.env("FLIGHT_TREE", "fork");
		String which = Campaign.env("FLIGHT_SET", "all");
		ThrustCurveMotorSetDatabase bundled = bundledDb();
		install(bundled);

		List<Case> orkCases = new ArrayList<>();
		List<Case> cdxCases = new ArrayList<>();
		if (which.equals("all") || which.contains("examples")) {
			for (File f : list("core/src/main/resources/datafiles/examples", ".ork")) {
				int n = simCount(f);
				for (int i = 0; i < n; i++) {
					orkCases.add(new Case("example", f, i, false));
				}
			}
		}
		if (which.equals("all") || which.contains("corpus")) {
			for (File f : list("paper/data/ork/sounding_rockets", ".ork")) {
				orkCases.add(new Case("sounding", f, 0, false));
			}
			for (String dir : new String[] { "core/src/test/resources/file/rasaero/export", "test-writing" }) {
				for (File f : list(dir, ".ork")) {
					int n = simCount(f);
					for (int i = 0; i < n; i++) {
						orkCases.add(new Case("misc-ork", f, i, false));
					}
				}
			}
			for (String dir : new String[] { "simvreal/RasAero Sims", "simvreal/TwoToTango", "simvreal/Docs/Mesos" }) {
				for (File f : list(dir, ".cdx1")) {
					cdxCases.add(new Case(dir.contains("Tango") ? "twototango" : dir.contains("Mesos") ? "mesos"
							: "simvreal", f, 0, true));
				}
			}
		}
		// Shard by case index within each phase (the expensive sounding/CDX cases spread out).
		List<Case> ork = new ArrayList<>(), cdx = new ArrayList<>();
		for (int i = 0; i < orkCases.size(); i++) {
			if (Campaign.inShard(i)) {
				ork.add(orkCases.get(i));
			}
		}
		for (int i = 0; i < cdxCases.size(); i++) {
			if (Campaign.inShard(i + 7)) {
				cdx.add(cdxCases.get(i));
			}
		}

		List<Out> outs = new ArrayList<>();
		install(bundled);
		outs.addAll(Campaign.parallel("flights-ork", ork.size(), k -> run(ork.get(k))));
		install(corpusDb());
		outs.addAll(Campaign.parallel("flights-cdx", cdx.size(), k -> run(cdx.get(k))));

		try (PrintWriter w = Campaign.writer("flights-" + tree + "-" + Campaign.shardTag() + ".tsv")) {
			w.println("tree\tset\tfile\tsim\tsimName\tstatus\tapogee_m\tmaxVel\tmaxMach\ttApogee\trailStab_cal"
					+ "\trailVel\tflightTime\tgroundHit\tbranches\twarnings\thighWarnings\tdeterministic\tseconds"
					+ "\terror\twarningText");
			for (Out o : outs) {
				boolean det = Double.compare(o.apogee, o.apogee2) == 0;
				w.println(Campaign.fmt("%s\t%s\t%s\t%d\t%s\t%s\t%.3f\t%.3f\t%.4f\t%.3f\t%.4f\t%.3f\t%.2f\t%b\t%d\t%d\t%d"
						+ "\t%b\t%.1f\t%s\t%s", tree, o.c.set, o.c.file.getName(), o.c.simIndex, o.simName, o.status,
						o.apogee, o.maxVel, o.maxMach, o.tApogee, o.railStab, o.railVel, o.flightTime, o.groundHit,
						o.branches, o.warnings, o.highWarnings, det, o.seconds, o.error, o.warningText));
			}
		}
		System.out.println(Campaign.fmt("flights %s %s: %d cases, cpu=%.0fs", tree, Campaign.shardTag(), outs.size(),
				Campaign.taskCpuSeconds()));
	}
}
