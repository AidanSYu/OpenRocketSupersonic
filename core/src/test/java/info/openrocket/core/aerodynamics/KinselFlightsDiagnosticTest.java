package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.io.File;
import java.io.FileInputStream;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.function.Consumer;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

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
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.models.atmosphere.ExtendedISAModel;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.RailButton;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.simulation.FlightData;
import info.openrocket.core.simulation.SimulationOptions;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.TestRepo;

/**
 * Diagnostic only (no gates, no default changed): why ORP's altimeter-equivalent apogee sits
 * below the barometric records of Ray Kinsel's five fin-can rockets (Torrent, Rabia, Rabia
 * Short Fin Can, Blister, Hubbub), with A-601 and the other barometric corpus flights as
 * controls. Each candidate explanation is applied to the imported rocket or its launch
 * conditions one at a time and the change in the compared apogee is printed, together with
 * the drag breakdown and RASAero II's own trajectory numbers stored in each CDX1.
 *
 * <p>Run: {@code ./gradlew :core:test --tests '*KinselFlightsDiagnosticTest' -Pdiagnostics -Pverbose}
 */
@ResourceLock("AERO_CPU_HEAVY")
@Tag("diagnostic")
public class KinselFlightsDiagnosticTest extends BaseTestCase {

	private static final double FT = 3.28084;

	/** file, name, measured apogee (ft), record type, Kinsel fin can. */
	record Case(String file, String name, double realFt, String record, boolean kinsel) {
		boolean baro() {
			return record.equals("Baro");
		}
	}

	static final List<Case> CASES = List.of(
			new Case("Torrent.CDX1", "Torrent", 12807, "Baro", true),
			new Case("Rabia.CDX1", "Rabia", 12745, "Baro", true),
			new Case("Hubbub.alx1", "Hubbub", 10750, "Baro", true),
			new Case("Rabia-ShortFinCan.CDX1", "Rabia SFC", 10584, "Baro", true),
			new Case("Blister.CDX1", "Blister", 9026, "Baro", true),
			new Case("Kinsel_P4935_A-601_Rocket.CDX1", "A-601", 42771, "GPS", false),
			new Case("DontDebateThisN5800MinDia.CDX1", "Don't Debate This", 56573, "Baro", false),
			new Case("Raven.CDX1", "Raven", 8815, "Baro", false),
			new Case("IonDrive.CDX1", "Ion Drive", 8027, "Baro", false),
			new Case("CancerDescending.CDX1", "Cancer Descending", 6188, "Baro", false),
			new Case("Byrum.CDX1", "Byrum", 5732, "Baro", false),
			new Case("Gibb.CDX1", "Gibb", 3913, "Baro", false),
			new Case("Thunder&Lightning.CDX1", "Thunder & Lightning", 3577, "Baro", false),
			new Case("EZI65-1.CDX1", "EZI-65 J450ST", 3965, "Baro", false),
			new Case("CalIsp1.CDX1", "CalIsp 04 T3", 3964, "Baro", false),
			new Case("CalIsp2.CDX1", "CalIsp 04 T1", 3837, "Baro", false),
			new Case("CalIsp3.CDX1", "CalIsp 04 T2", 3710, "Baro", false),
			new Case("CalIsp4.CDX1", "CalIsp 05 Col", 5085, "Baro", false),
			new Case("CalIsp5.CDX1", "CalIsp 05 Dis", 4930, "Baro", false));

	@BeforeAll
	static void loadMotors() {
		RASAeroMotorsLoader.clearAllMotors();
		File rasp = TestRepo.find("simvreal/rasp.eng");
		if (rasp == null) {
			return;
		}
		try (InputStream s = new FileInputStream(rasp)) {
			for (ThrustCurveMotor.Builder b : new RASPMotorLoader().load(s, "rasp.eng")) {
				try {
					RASAeroMotorsLoader.addMotorToCache(b.build());
				} catch (Exception ignored) {
					// as SimVRealBenchmarkTest
				}
			}
		} catch (Exception e) {
			TestLog.println("Could not load rasp.eng: " + e);
		}
	}

	@AfterAll
	static void clearMotors() {
		RASAeroMotorsLoader.clearAllMotors();
	}

	static File cdx1For(File input) throws Exception {
		if (!RASAeroPublishedComparisonTest.isAlx1(input)) {
			return input;
		}
		File out = new File(TestRepo.reportDir("kinsel-diagnostic"), input.getName().replace(".alx1", ".CDX1"));
		Files.writeString(out.toPath(), RASAeroPublishedComparisonTest.alx1ToCdx1(input), StandardCharsets.UTF_8);
		return out;
	}

	static final class Result {
		double geoFt, baroFt, compFt, maxV, tApogee, maxMach;
		String err;
	}

	static Result fly(File cdx1, boolean baro, Consumer<Rocket> geometry, Consumer<SimulationOptions> options) {
		Result r = new Result();
		try {
			OpenRocketDocument doc = new GeneralRocketLoader(cdx1).load();
			Simulation sim = doc.getSimulations().get(0);
			SimulationOptions o = sim.getOptions();
			o.setTimeStep(0.05);
			o.setMaximumStepAngle(Math.toRadians(3));
			o.setMaxSimulationTime(2400);
			o.setRandomSeed(SimVRealBenchmarkTest.BENCHMARK_RANDOM_SEED);
			if (geometry != null) {
				geometry.accept(doc.getRocket());
			}
			if (options != null) {
				options.accept(o);
			}
			sim.simulate();
			FlightData d = sim.getSimulatedData();
			r.geoFt = d.getMaxAltitude() * FT;
			r.baroFt = SimVRealBenchmarkTest.baroIndicatedApogee(o, d.getMaxAltitude()) * FT;
			r.compFt = baro ? r.baroFt : r.geoFt;
			r.maxV = d.getMaxVelocity() * FT;
			r.tApogee = d.getTimeToApogee();
			r.maxMach = d.getMaxMachNumber();
		} catch (Exception e) {
			r.err = e.toString();
		}
		return r;
	}

	/** Standard-day temperature at the launch-site elevation, so the column is ISA. */
	static void standardDay(SimulationOptions o) {
		o.setLaunchTemperature(new ExtendedISAModel().getConditions(o.getLaunchAltitude()).getTemperature());
	}

	/** Station pressure of a standard day at the launch site (ignores any entered barometric pressure). */
	static void standardPressure(SimulationOptions o) {
		o.setLaunchPressure(new ExtendedISAModel().getConditions(o.getLaunchAltitude()).getPressure());
	}

	/** Removes the fin-can step: the fin-can tube and its shoulder take the body-tube radius. */
	static void noFinCanStep(Rocket rocket) {
		for (RocketComponent c : rocket) {
			if (c instanceof Transition t && "Fin Can Shoulder".equals(t.getName())) {
				t.setAftRadius(t.getForeRadius());
			}
		}
		for (RocketComponent c : rocket) {
			if (c instanceof BodyTube b && "Fin Can".equals(b.getName())) {
				for (RocketComponent s : rocket) {
					if (s instanceof Transition t && "Fin Can Shoulder".equals(t.getName())) {
						b.setOuterRadius(t.getForeRadius());
					}
				}
			}
		}
	}

	static void noRailButtons(Rocket rocket) {
		List<RocketComponent> buttons = new ArrayList<>();
		for (RocketComponent c : rocket) {
			if (c instanceof RailButton) {
				buttons.add(c);
			}
		}
		for (RocketComponent b : buttons) {
			b.getParent().removeChild(b);
		}
	}

	static void squareFins(Rocket rocket) {
		for (RocketComponent c : rocket) {
			if (c instanceof FinSet f) {
				f.setCrossSection(FinSet.CrossSection.SQUARE);
			}
		}
	}

	/** Lengthens a steep fin-can shoulder to 0.75 in (the length on Rabia and Blister), same radii. */
	static void longShoulder(Rocket rocket) {
		for (RocketComponent c : rocket) {
			if (c instanceof Transition t && "Fin Can Shoulder".equals(t.getName()) && t.getLength() < 0.75 * 0.0254) {
				t.setLength(0.75 * 0.0254);
			}
		}
	}

	static void smoothPaint(Rocket rocket) {
		for (RocketComponent c : rocket) {
			if (c instanceof info.openrocket.core.rocketcomponent.ExternalComponent e) {
				e.setFinish(info.openrocket.core.rocketcomponent.ExternalComponent.Finish.OPTIMUM);
			}
		}
	}

	static void lighter(Rocket rocket) {
		info.openrocket.core.rocketcomponent.AxialStage s = rocket.getStage(0);
		if (s.isMassOverridden()) {
			s.setOverrideMass(s.getOverrideMass() - 0.45359237);
		}
	}

	/** RASAero's own result written into a CDX1 (MaxAltitude, MaxVelocity, TimetoApogee). */
	static String rasaeroStored(File cdx1) throws Exception {
		String s = Files.readString(cdx1.toPath(), StandardCharsets.ISO_8859_1);
		return String.format(Locale.ROOT, "RASAero stored: apogee %s ft, Vmax %s ft/s, t_apogee %s s",
				tag(s, "MaxAltitude"), tag(s, "MaxVelocity"), tag(s, "TimetoApogee"));
	}

	private static String tag(String s, String t) {
		Matcher m = Pattern.compile("<" + t + ">([^<]*)</" + t + ">").matcher(s);
		return m.find() ? m.group(1) : "-";
	}

	static String dragBreakdown(File cdx1) throws Exception {
		OpenRocketDocument doc = new GeneralRocketLoader(cdx1).load();
		FlightConfiguration config = doc.getRocket().getSelectedConfiguration();
		StringBuilder sb = new StringBuilder();
		BarrowmanCalculator calc = new BarrowmanCalculator();
		for (double mach : new double[] { 0.3, 0.8, 1.1 }) {
			FlightConditions fc = new FlightConditions(config);
			fc.setMach(mach);
			fc.setAOA(0);
			Map<RocketComponent, AerodynamicForces> map = calc.getForceAnalysis(config, fc, new WarningSet());
			AerodynamicForces total = map.get(doc.getRocket());
			sb.append(String.format(Locale.ROOT, "    M%.1f CD %.3f (friction %.3f pressure %.3f base %.3f)", mach,
					total.getCD(), total.getFrictionCD(), total.getPressureCD(), total.getBaseCD()));
			for (Map.Entry<RocketComponent, AerodynamicForces> e : map.entrySet()) {
				RocketComponent c = e.getKey();
				if (c instanceof Transition && "Fin Can Shoulder".equals(c.getName()) || c instanceof RailButton) {
					sb.append(String.format(Locale.ROOT, " | %s p%.4f f%.4f", c.getName(),
							e.getValue().getPressureCD(), e.getValue().getFrictionCD()));
				}
			}
			sb.append(String.format(Locale.ROOT, " | Dref %.3f in%n", config.getReferenceLength() / 0.0254));
		}
		return sb.toString();
	}

	@Test
	void testKinselCandidates() throws Exception {
		File dir = TestRepo.find("simvreal/RasAero Sims");
		assumeTrue(dir != null, "simvreal/ rocket files not present, skipping");
		TestLog.println();
		TestLog.println("Kinsel fin-can diagnostic: compared apogee (Baro = altimeter-equivalent) and change vs baseline");
		TestLog.printf("%-20s %-24s %8s %8s %8s %8s %8s %7s %6s%n", "Flight", "Variant", "Geo ft", "Baro ft",
				"err%", "dGeo%", "dComp%", "Vmax", "tApo");
		for (Case c : CASES) {
			File in = new File(dir, c.file());
			if (!in.exists()) {
				TestLog.println(c.name() + ": missing");
				continue;
			}
			File cdx1 = cdx1For(in);
			Result base = fly(cdx1, c.baro(), null, null);
			print(c, "baseline", base, base);
			print(c, "wind 0", base, fly(cdx1, c.baro(), null, o -> o.getAverageWindModel().setAverage(0)));
			print(c, "standard-day temp", base, fly(cdx1, c.baro(), null, KinselFlightsDiagnosticTest::standardDay));
			print(c, "temp -10 F", base, fly(cdx1, c.baro(), null,
					o -> o.setLaunchTemperature(o.getLaunchTemperature() - 50.0 / 9)));
			print(c, "standard pressure", base,
					fly(cdx1, c.baro(), null, KinselFlightsDiagnosticTest::standardPressure));
			print(c, "no fin-can step", base, fly(cdx1, c.baro(), KinselFlightsDiagnosticTest::noFinCanStep, null));
			print(c, "no rail buttons", base, fly(cdx1, c.baro(), KinselFlightsDiagnosticTest::noRailButtons, null));
			print(c, "square fin edges", base, fly(cdx1, c.baro(), KinselFlightsDiagnosticTest::squareFins, null));
			print(c, "fin-can shoulder 0.75 in", base,
					fly(cdx1, c.baro(), KinselFlightsDiagnosticTest::longShoulder, null));
			print(c, "smooth paint (5 um)", base, fly(cdx1, c.baro(), KinselFlightsDiagnosticTest::smoothPaint, null));
			print(c, "launch mass -1 lb", base, fly(cdx1, c.baro(), KinselFlightsDiagnosticTest::lighter, null));
			print(c, "humidity 50%", base, fly(cdx1, c.baro(), null, o -> o.setLaunchRelativeHumidity(0.5)));
			TestLog.println("    " + rasaeroStored(cdx1));
			TestLog.print(dragBreakdown(cdx1));
		}
	}

	private static void print(Case c, String variant, Result base, Result v) {
		if (v.err != null) {
			TestLog.printf("%-20s %-24s ERROR %s%n", c.name(), variant, v.err);
			return;
		}
		TestLog.printf(Locale.ROOT, "%-20s %-24s %8.0f %8.0f %+7.2f%% %+7.2f%% %+7.2f%% %7.0f %6.2f%s%n", c.name(),
				variant, v.geoFt, v.baroFt, 100 * (v.compFt - c.realFt()) / c.realFt(),
				100 * (v.geoFt - base.geoFt) / base.geoFt, 100 * (v.compFt - base.compFt) / base.compFt, v.maxV,
				v.tApogee, variant.equals("baseline") ? String.format(Locale.ROOT, "  M%.2f %s", v.maxMach, c.record())
						: "");
	}
}
