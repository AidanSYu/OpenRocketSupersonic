package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.BufferedReader;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Locale;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.google.inject.Guice;

import info.openrocket.core.ServicesForTesting;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.TestRepo;
import info.openrocket.core.util.ValidationLedger;

/**
 * The split of the Basic Finner pitch damping into Cmq and Cm_alpha-dot against the
 * forced-oscillation CFD of Sznajder, "Computational determination of dynamic stability
 * derivatives", Transactions on Aerospace Research 281 (2025) 98-121, Fig. 6 (Cm_alpha-dot,
 * forced oscillation, CG 6.1 calibers from the nose; digitized in
 * {@code paper/data/csv/sznajder_anf_cmq_cfd_2025.csv}, reading uncertainty about 8).
 * <p>
 * Range data resolve only the sum. The CFD finds Cm_alpha-dot positive (destabilising) at
 * M 1.05-1.5, peaking near M 1.1, and small and negative above M 1.7. Supersonic linear theory of
 * the fins (the lift lags the incidence, Garrick &amp; Rubinow, NACA Report 846; finite span by
 * {@code SupersonicFinDamping}) gives the same shape: measured +95 / +44 / +14 at M 1.10 / 1.30 /
 * 1.50 against the CFD's +118 / +60 / +10, then +2 at M 1.7 and -4 to -9 from M 2 against -10
 * to -25 (the model's negative part is the cylinder's apparent mass and the fins' tip relief).
 * Gates: within 30 % where the CFD exceeds +50, negative where it is below -15 at M 2 and above. The former
 * heuristic Cm_alpha-dot = 0.4 Cmq was -190 to -60 over the same range, of the wrong sign
 * transonically.
 */
public class SznajderCmAlphaDotComparatorTest {

	private static final String CSV = "paper/data/csv/sznajder_anf_cmq_cfd_2025.csv";
	private static final double D = 0.030;
	private static final double CG = 6.1 * D;

	@BeforeAll
	static void setup() {
		Application.setInjector(Guice.createInjector(new ServicesForTesting(), new PluginModule()));
	}

	private static double[] orp(double mach) {
		Rocket rocket = SupersonicTestRockets.makeBasicFinner();
		FlightConfiguration config = rocket.getSelectedConfiguration();
		FlightConditions conditions = new FlightConditions(config);
		conditions.setMach(mach);
		conditions.setAOA(0.0);
		conditions.setPitchCenter(new Coordinate(CG, 0, 0, 0));
		conditions.setPitchRate(0.05);
		AerodynamicForces f = new BarrowmanCalculator().getAerodynamicForces(config, conditions, new WarningSet());
		return new double[] { f.getCmq(), f.getCmAlphaDot() };
	}

	@Test
	void alphaDotDerivativeFollowsForcedOscillationCfd() throws IOException {
		StringBuilder sb = new StringBuilder("Basic Finner Cm_alpha-dot, CG 6.1 cal: M, CFD (FOM), ORP\n");
		int checked = 0;
		ValidationLedger.begin("sznajder-cmalphadot");
		try (BufferedReader r = Files.newBufferedReader(TestRepo.require(CSV).toPath(), StandardCharsets.UTF_8)) {
			String line;
			while ((line = r.readLine()) != null) {
				if (line.startsWith("#") || line.startsWith("mach")) {
					continue;
				}
				String[] f = line.split(",", -1);
				if (f.length < 6 || f[3].isEmpty() || !"FOM".equals(f[5])) {
					continue;
				}
				double mach = Double.parseDouble(f[0]);
				double cfd = Double.parseDouble(f[3]);
				if (mach < 1.1) {
					// below M 1.1 the model is blended from the subsonic one
					continue;
				}
				double model = orp(mach)[1];
				sb.append(String.format(Locale.US, "  M %.2f  %7.1f  %7.1f%n", mach, cfd, model));
				if (cfd >= 50) {
					// The transonic lift lag: within 30 % of the CFD
					ValidationLedger.point("sznajder-cmalphadot", "M " + mach, model, cfd);
					assertTrue(Math.abs(model - cfd) <= 0.3 * cfd, String.format("M %.2f: %.1f vs %.1f", mach, model, cfd));
					checked++;
				} else if (cfd <= -15 && mach >= 2) {
					// Damping sign at higher Mach
					assertTrue(model < 0, String.format("M %.2f: %.1f vs %.1f", mach, model, cfd));
					checked++;
				}
			}
		}
		TestLog.println(sb);
		assertTrue(checked >= 5, "checked " + checked);
	}
}
