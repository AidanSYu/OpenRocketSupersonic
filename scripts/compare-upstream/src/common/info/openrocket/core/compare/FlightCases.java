package info.openrocket.core.compare;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;

/**
 * The flight cases of OpenRocket Plus's apogee benchmarks, copied from its test sources so both
 * programs fly the same list: SimVRealBenchmarkTest (24 flights), RASAeroPublishedComparisonTest
 * (the 36-row published table, read from the metadata CSV in the repository) and
 * SoundingRocketCorpusV2Test (sounding rockets and historical solids).
 */
final class FlightCases {

	private FlightCases() {
	}

	/** One SimVReal flight: CDX1 file, real apogee, RASAero II's prediction embedded in the CDX1. */
	record SimVReal(String cdx1, String name, double realFt, double rasaeroFt, String record) {
	}

	/** SimVRealBenchmarkTest.getValidationCases(), in the same order. */
	static List<SimVReal> simVReal() {
		List<SimVReal> c = new ArrayList<>();
		c.add(new SimVReal("Byrum.CDX1", "Byrum", 5732, 5281, "Baro"));
		c.add(new SimVReal("CancerDescending.CDX1", "Cancer Descending", 6188, 6328, "Baro"));
		c.add(new SimVReal("EZI65-1.CDX1", "EZI-65 J450ST", 3965, 4214, "Baro"));
		c.add(new SimVReal("Gibb.CDX1", "Gibb", 3913, 4205, "Baro"));
		c.add(new SimVReal("IonDrive.CDX1", "Ion Drive", 8027, 8642, "Baro"));
		c.add(new SimVReal("Raven.CDX1", "Raven", 8815, 9332, "Baro"));
		c.add(new SimVReal("Thunder&Lightning.CDX1", "Thunder & Lightning", 3577, 3989, "Baro"));
		c.add(new SimVReal("Blister.CDX1", "Blister", 9026, 8301, "Baro"));
		c.add(new SimVReal("Rabia.CDX1", "Rabia", 12745, 12197, "Baro"));
		c.add(new SimVReal("Rabia-ShortFinCan.CDX1", "Rabia Short Fin Can", 10584, 10225, "Baro"));
		c.add(new SimVReal("Torrent.CDX1", "Torrent", 12807, 13717, "Baro"));
		c.add(new SimVReal("CalIsp1.CDX1", "Caliber Isp 04 Team 3", 3964, 3876, "Baro"));
		c.add(new SimVReal("CalIsp2.CDX1", "Caliber Isp 04 Team 1", 3837, 3948, "Baro"));
		c.add(new SimVReal("CalIsp3.CDX1", "Caliber Isp 04 Team 2", 3710, 3876, "Baro"));
		c.add(new SimVReal("CalIsp4.CDX1", "Caliber Isp 05 Columbia", 5085, 4847, "Baro"));
		c.add(new SimVReal("CalIsp5.CDX1", "Caliber Isp 05 Discovery", 4930, 4836, "Baro"));
		c.add(new SimVReal("L500Roc.CDX1", "Kline-Rogers L500", 24771, 26509, "Optical"));
		c.add(new SimVReal("DontDebateThisN5800MinDia.CDX1", "Don't Debate This", 56573, 61982, "Baro"));
		c.add(new SimVReal("Qu8k.CDX1", "Qu8k", 121478, 119684, "Accel"));
		c.add(new SimVReal("Proteus6.CDX1", "Proteus 6", 85067, 81499, "Accel"));
		c.add(new SimVReal("Full Metal Jacket1.CDX1", "Full Metal Jacket BALLS 005", 37981, 38772, "Optical"));
		c.add(new SimVReal("Full Metal Jacket2.CDX1", "Full Metal Jacket Black Rock 6", 30038, 32548, "Optical"));
		c.add(new SimVReal("Kinsel_P4935_A-601_Rocket.CDX1", "A-601 Kinsel", 42771, 41098, "GPS"));
		c.add(new SimVReal("AeroPac104KStageOne&Two-2.CDX1", "AeroPac 104K", 104659, 113786, "GPS"));
		return c;
	}

	/** SimVRealBenchmarkTest.DEVELOPMENT_LOCK: the 2026-05-01 development-lock flights. */
	static final Set<String> DEVELOPMENT_LOCK = Set.of("Thunder & Lightning", "EZI-65 J450ST", "Raven",
			"Don't Debate This", "Proteus 6", "Full Metal Jacket BALLS 005", "Full Metal Jacket Black Rock 6",
			"A-601 Kinsel", "AeroPac 104K");

	/** One row of RASAero's published apogee table (paper/data/csv/rasaero_published_altitude_2026_10_15.csv). */
	record Published(int idx, String name, String motors, String record, double realFt, double rasFt,
			String set, String input, Double ras2Cdx1Ft, String notes) {
		boolean baro() {
			return "Baro".equals(record);
		}
	}

	static List<Published> published() throws IOException {
		File csv = CompareEnv.input("rasaero_published_altitude_2026_10_15.csv");
		if (csv == null) {
			throw new IOException("compare-inputs/rasaero_published_altitude_2026_10_15.csv missing (run install.sh)");
		}
		List<String> lines = Files.readAllLines(csv.toPath(), StandardCharsets.UTF_8);
		List<Published> out = new ArrayList<>();
		for (String line : lines.subList(1, lines.size())) {
			if (line.isBlank()) {
				continue;
			}
			String[] c = line.split(",", -1);
			if (c.length != 15) {
				throw new IOException("metadata row must have 15 fields: " + line);
			}
			out.add(new Published(Integer.parseInt(c[0]), c[1], c[2], c[5], Double.parseDouble(c[6]),
					Double.parseDouble(c[7]), c[10], c[11], c[12].isBlank() ? null : Double.parseDouble(c[12]), c[14]));
		}
		return out;
	}

	/** One sounding-rocket corpus flight (SoundingRocketCorpusV2Test.Spec). */
	static final class Sounding {
		final String set, ork, vehicle, source;
		final double realFt, angleDeg, altitudeM;
		final boolean ascentOnly;
		double[] nozzleExitDiametersM = {};
		double launcherExitVelocityMps = 0;
		boolean calculatedReference = false;

		Sounding(String set, String ork, String vehicle, double realFt, String source, double angleDeg, double altitudeM,
				boolean ascentOnly) {
			this.set = set;
			this.ork = ork;
			this.vehicle = vehicle;
			this.realFt = realFt;
			this.source = source;
			this.angleDeg = angleDeg;
			this.altitudeM = altitudeM;
			this.ascentOnly = ascentOnly;
		}

		Sounding nozzles(double... d) {
			nozzleExitDiametersM = d;
			return this;
		}

		Sounding launcher(double v) {
			launcherExitVelocityMps = v;
			return this;
		}

		Sounding calculated() {
			calculatedReference = true;
			return this;
		}
	}

	static final double ARCAS_NOZZLE_EXIT_DIAMETER_M = 0.045768;
	static final double ARCAS_LAUNCHER_EXIT_VELOCITY_MPS = 80 * 0.3048;

	/** SOUNDING then HISTORICAL of SoundingRocketCorpusV2Test, in report order. */
	static List<Sounding> sounding() {
		List<Sounding> s = new ArrayList<>();
		s.add(new Sounding("sounding", "heros3.ork", "HEROS 3", 106_000.0,
				"Kobald 2018 JSASS p.312-313 (Esrange 8 Nov 2016, GPS apogee)", 10.0, 391.0, false));
		s.add(new Sounding("sounding", "arcas_blunt_f2.ork", "Arcas Performance Flight 2 (blunt)", 78_000.0,
				"DTIC AD-235341 p.15", 5.0, 1219.2, false).nozzles(ARCAS_NOZZLE_EXIT_DIAMETER_M)
				.launcher(ARCAS_LAUNCHER_EXIT_VELOCITY_MPS));
		s.add(new Sounding("sounding", "arcas_blunt.ork", "Arcas Performance Flight 3 (blunt)", 90_200.0,
				"DTIC AD-235341 p.15-16", 5.0, 1219.2, false).nozzles(ARCAS_NOZZLE_EXIT_DIAMETER_M)
				.launcher(ARCAS_LAUNCHER_EXIT_VELOCITY_MPS));
		s.add(new Sounding("sounding", "arcas_secant.ork", "Arcas Performance Flight 4 (secant)", 178_000.0,
				"DTIC AD-235341 p.16", 5.0, 1219.2, false).nozzles(ARCAS_NOZZLE_EXIT_DIAMETER_M)
				.launcher(ARCAS_LAUNCHER_EXIT_VELOCITY_MPS));
		s.add(new Sounding("sounding", "arcas_secant.ork", "Arcas Performance Flight 5 (secant)", 171_400.0,
				"DTIC AD-235341 p.16", 5.0, 1219.2, false).nozzles(ARCAS_NOZZLE_EXIT_DIAMETER_M)
				.launcher(ARCAS_LAUNCHER_EXIT_VELOCITY_MPS));
		s.add(new Sounding("sounding", "nike_apache.ork", "Nike-Apache NASA 14.108 GI", 528_000.0,
				"Dembrow/Jamieson 1963; NASA TM X-55700", 7.0, 0.0, false));
		s.add(new Sounding("sounding", "bbv.ork", "Black Brant V VB (AAF-VB-32)", 897_638.0,
				"DTIC AD0733141 p.10 / p.14 Table 1", 5.0, 30.0, false));
		s.add(new Sounding("historical", "nike_apache_1965_14_75_gr.ork", "Nike-Apache NASA 14.75 GR (Wallops 1965)",
				570_000.0, "X-721-67-103 Fig 3 p.13", 9.9, 0.0, true));
		s.add(new Sounding("historical", "nike_apache_1965_14_78_ua.ork", "Nike-Apache NASA 14.78 UA (White Sands 1965)",
				490_000.0, "X-721-67-103 Fig 10 p.20", 5.0, 1219.2, true));
		s.add(new Sounding("historical", "nike_apache_1965_14_133_na.ork", "Nike-Apache NASA 14.133 NA (Wallops 1965)",
				470_000.0, "X-721-67-103 Fig 16 p.26", 10.0, 0.0, true));
		s.add(new Sounding("historical", "nike_apache_1965_14_210_gi.ork", "Nike-Apache NASA 14.210 GI (Wallops 1965)",
				535_000.0, "X-721-67-103 Fig 23 p.33", 6.0, 0.0, true));
		s.add(new Sounding("historical", "nike_apache_1965_14_213_ui.ork", "Nike-Apache NASA 14.213 UI (Wallops 1965)",
				495_000.0, "X-721-67-103 Fig 30 p.40", 6.9, 0.0, true));
		s.add(new Sounding("historical", "nike_apache_1965_14_214_ui.ork", "Nike-Apache NASA 14.214 UI (Wallops 1965)",
				500_000.0, "X-721-67-103 Fig 37 p.47", 6.0, 0.0, true));
		s.add(new Sounding("historical", "nike_apache_1965_14_242_ue.ork", "Nike-Apache NASA 14.242 UE (Wallops 1965)",
				555_000.0, "X-721-67-103 Fig 44 p.54", 13.0, 0.0, true));
		s.add(new Sounding("historical", "nike_apache_1965_14_244_ui.ork", "Nike-Apache NASA 14.244 UI (Wallops 1965)",
				590_000.0, "X-721-67-103 Fig 51 p.61", 10.0, 0.0, true));
		s.add(new Sounding("historical", "nike_apache_1965_14_247_ui.ork", "Nike-Apache NASA 14.247 UI (Wallops 1965)",
				595_000.0, "X-721-67-103 Fig 58 p.68", 10.0, 0.0, true));
		s.add(new Sounding("historical", "nike_cajun_um.ork", "Nike-Cajun UM Sounding (Wallops 1956-57)", 426_000.0,
				"NACA RM L57D26 p.5", 15.0, 0.0, true));
		s.add(new Sounding("historical", "nike_cajun_hurricane.ork", "Nike-Cajun Hurricane (Wallops 1956-57)", 404_000.0,
				"NACA RM L57D26 Fig 7 p.21 (calculated reference)", 15.0, 0.0, true).calculated());
		s.add(new Sounding("historical", "nike_deacon_flight1.ork", "Nike-Deacon no.1 (Wallops 1955)", 356_000.0,
				"NACA TN 3739 p.1, p.5-6", 15.0, 0.0, true));
		s.add(new Sounding("historical", "nike_deacon_flight2.ork", "Nike-Deacon no.2 (Wallops 1955)", 350_000.0,
				"NACA TN 3739 p.1, p.5-6", 15.0, 0.0, true));
		return s;
	}
}
