package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.io.FileInputStream;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceLock;

import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.file.motor.RASPMotorLoader;
import info.openrocket.core.file.rasaero.RASAeroMotorsLoader;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.simulation.FlightData;
import info.openrocket.core.simulation.SimulationStatus;
import info.openrocket.core.simulation.exception.SimulationException;
import info.openrocket.core.simulation.listeners.AbstractSimulationListener;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.TestParallel;
import info.openrocket.core.util.TestRepo;

/**
 * Diagnostic (no accuracy gate): how much the apogee of the SimVReal corpus flights moves if the
 * applied pitch and yaw damping is scaled to the level of the Basic Finner range data instead of
 * the planar derivative the model computes.
 * <p>
 * At the M 1.077 multi-fit group of ADA636861 the model's Cmq + Cm_alpha-dot is 1.65 times the
 * range value (see {@link BasicFinnerPitchDampingReferencesTest}), so the range-data level is
 * 0.60 of the model's. Two scenarios, each against the unchanged model:
 * <ul>
 *   <li><b>transonic</b>: damping x 0.60 at M 1.0-1.3, where the model sits above the range data;</li>
 *   <li><b>all Mach</b>: damping x 0.60 throughout the flight, an upper bound.</li>
 * </ul>
 * The scaling is applied by a listener to the moments, the derivative and Cm/Cyaw together, as in
 * {@code RotaryDampingTest}; the model itself is unchanged. Skipped without the validation corpus.
 */
@ResourceLock("AERO_CPU_HEAVY")
@Tag("diagnostic")
public class PitchDampingApogeeSensitivityTest extends BaseTestCase {

	private static final String SIMVREAL_DIR = "simvreal/RasAero Sims";
	private static final String RASP_ENG_PATH = "simvreal/rasp.eng";

	/** Range value over model value at the ADA636861 M 1.077 group (-322.4 / -533.5). */
	private static final double RANGE_OVER_MODEL = 0.60;
	private static final double TRANSONIC_LOW_MACH = 1.0;
	private static final double TRANSONIC_HIGH_MACH = 1.3;

	@BeforeAll
	static void loadMotors() {
		RASAeroMotorsLoader.clearAllMotors();
		File file = TestRepo.find(RASP_ENG_PATH);
		if (file == null) {
			return;
		}
		try (InputStream stream = new FileInputStream(file)) {
			for (ThrustCurveMotor.Builder b : new RASPMotorLoader().load(stream, "rasp.eng")) {
				try {
					RASAeroMotorsLoader.addMotorToCache(b.build());
				} catch (Exception ignored) {
					// duplicate designations
				}
			}
		} catch (Exception e) {
			TestLog.println("Could not load " + file + ": " + e.getMessage());
		}
	}

	@AfterAll
	static void clearMotors() {
		RASAeroMotorsLoader.clearAllMotors();
	}

	/** Scales the applied linear pitch and yaw damping by {@code factor} inside a Mach range. */
	private static final class DampingScale extends AbstractSimulationListener {
		private final double factor;
		private final double lowMach;
		private final double highMach;
		private double mach = Double.NaN;

		DampingScale(double factor, double lowMach, double highMach) {
			this.factor = factor;
			this.lowMach = lowMach;
			this.highMach = highMach;
		}

		@Override
		public FlightConditions postFlightConditions(SimulationStatus status, FlightConditions conditions) {
			mach = conditions.getMach();
			return conditions;
		}

		@Override
		public AerodynamicForces postAerodynamicCalculation(SimulationStatus status, AerodynamicForces forces)
				throws SimulationException {
			if (!(mach >= lowMach && mach <= highMach)
					|| !BarrowmanStabilityCalculator.isLinearDampingDefined(forces.getPitchDampingDerivative())) {
				return forces;
			}
			// BarrowmanCalculator applied Cm -= pitch moment and Cyaw += yaw moment
			forces.setCm(forces.getCm() + forces.getPitchDampingMoment() * (1 - factor));
			forces.setCyaw(forces.getCyaw() - forces.getYawDampingMoment() * (1 - factor));
			forces.setPitchDampingMoment(forces.getPitchDampingMoment() * factor);
			forces.setYawDampingMoment(forces.getYawDampingMoment() * factor);
			forces.setCmq(forces.getCmq() * factor);
			forces.setCmAlphaDot(forces.getCmAlphaDot() * factor);
			return forces;
		}
	}

	/** @return {apogee m, max Mach}, or null if the flight did not complete */
	private static double[] fly(File cdx1, DampingScale listener) throws Exception {
		OpenRocketDocument doc = new GeneralRocketLoader(cdx1).load();
		if (doc.getSimulations().isEmpty()) {
			return null;
		}
		Simulation sim = doc.getSimulations().get(0);
		sim.getOptions().setTimeStep(0.05);
		sim.getOptions().setMaximumStepAngle(Math.toRadians(3));
		sim.getOptions().setMaxSimulationTime(2400);
		sim.getOptions().setRandomSeed(SimVRealBenchmarkTest.BENCHMARK_RANDOM_SEED);
		if (listener == null) {
			sim.simulate();
		} else {
			sim.simulate(listener);
		}
		FlightData data = sim.getSimulatedData();
		if (data == null || !(data.getMaxAltitude() > 1)) {
			return null;
		}
		return new double[] { data.getMaxAltitude(), data.getMaxMachNumber() };
	}

	private record Row(String name, double apogee, double maxMach, double transonicPct, double allMachPct) {
	}

	@Test
	void apogeeSensitivityToRangeLevelDamping() throws Exception {
		File dir = TestRepo.find(SIMVREAL_DIR);
		org.junit.jupiter.api.Assumptions.assumeTrue(dir != null, "SimVReal corpus not found");

		List<SimVRealBenchmarkTest.ValidationCase> cases = new ArrayList<>();
		for (SimVRealBenchmarkTest.ValidationCase vc : SimVRealBenchmarkTest.getValidationCases()) {
			if (new File(dir, vc.cdx1File).exists()) {
				cases.add(vc);
			}
		}
		List<Row> rows = TestParallel.map(cases, 1500, vc -> {
			File cdx1 = new File(dir, vc.cdx1File);
			double[] base = fly(cdx1, null);
			double[] transonic = fly(cdx1, new DampingScale(RANGE_OVER_MODEL, TRANSONIC_LOW_MACH, TRANSONIC_HIGH_MACH));
			double[] all = fly(cdx1, new DampingScale(RANGE_OVER_MODEL, 0, Double.POSITIVE_INFINITY));
			if (base == null || transonic == null || all == null) {
				return new Row(vc.rocketName, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
			}
			return new Row(vc.rocketName, base[0], base[1], 100 * (transonic[0] / base[0] - 1),
					100 * (all[0] / base[0] - 1));
		});

		StringBuilder s = new StringBuilder();
		s.append(String.format(Locale.US, "Apogee change with the damping scaled x %.2f (range-data level)%n",
				RANGE_OVER_MODEL));
		s.append(String.format(Locale.US, "%-32s %10s %7s %14s %12s%n", "flight", "apogee_m", "maxM",
				"M1.0-1.3_%", "allMach_%"));
		double sumT = 0, maxT = 0, sumA = 0, maxA = 0;
		int n = 0;
		for (Row r : rows) {
			s.append(String.format(Locale.US, "%-32s %10.0f %7.2f %+14.3f %+12.3f%n", r.name(), r.apogee(),
					r.maxMach(), r.transonicPct(), r.allMachPct()));
			if (Double.isFinite(r.apogee()) && r.maxMach() >= 1.05) {
				sumT += Math.abs(r.transonicPct());
				maxT = Math.max(maxT, Math.abs(r.transonicPct()));
				sumA += Math.abs(r.allMachPct());
				maxA = Math.max(maxA, Math.abs(r.allMachPct()));
				n++;
			}
		}
		s.append(String.format(Locale.US,
				"%nFlights reaching M 1.05: %d. |apogee change| M 1.0-1.3 scaling: mean %.3f %%, max %.3f %%;"
						+ " all-Mach scaling: mean %.3f %%, max %.3f %%%n",
				n, sumT / Math.max(n, 1), maxT, sumA / Math.max(n, 1), maxA));
		TestLog.println(s);
		assertTrue(n > 0, "no corpus flight reached M 1.05");
	}
}
