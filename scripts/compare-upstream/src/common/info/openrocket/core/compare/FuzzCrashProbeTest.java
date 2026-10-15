package info.openrocket.core.compare;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.RocketComponent;

/**
 * Diagnoses rockets of the fuzz campaign that crashed: for each seed in
 * {@code -PcompareFuzzProbeSeeds=a,b,...}, builds the rocket and computes the launch mass
 * properties (what the fuzz probe does first) as built, then again with every fin set's
 * cross-section switched to each of SQUARE, ROUNDED and AIRFOIL, to tell whether a crash depends
 * on the cross-section substituted for stock OpenRocket.
 */
public class FuzzCrashProbeTest {

	@BeforeAll
	static void setup() {
		Compat.installInjector(false, List.of());
		FuzzCampaignTest.quietLogging();
	}

	static String tryLaunch(FuzzRandomRocketFactory.Built b) {
		try {
			FuzzCompat.launchCG(b.rocket.getSelectedConfiguration());
			return "ok";
		} catch (Throwable t) {
			return t.getClass().getSimpleName() + ": " + t.getMessage();
		}
	}

	@Test
	void probe() throws Exception {
		String list = CompareEnv.setting("fuzzProbeSeeds", null);
		assumeTrue(list != null, "set -PcompareFuzzProbeSeeds=seed,seed,...");
		try (PrintWriter w = CompareEnv.writer("fuzz-crashprobe.txt")) {
			for (String s : list.split(",")) {
				long seed = Long.parseLong(s.trim());
				FuzzRandomRocketFactory.Built b = FuzzRandomRocketFactory.build(seed);
				w.println(seed + " as built (substitutions: " + b.substitutions + "): " + tryLaunch(b));
				for (String cs : new String[] { "SQUARE", "ROUNDED", "AIRFOIL" }) {
					FuzzRandomRocketFactory.Built c = FuzzRandomRocketFactory.build(seed);
					List<FinSet> fins = new ArrayList<>();
					for (RocketComponent rc : c.rocket) {
						if (rc instanceof FinSet) {
							fins.add((FinSet) rc);
						}
					}
					for (FinSet f : fins) {
						f.setCrossSection(FinSet.CrossSection.valueOf(cs));
					}
					w.println(seed + " all fin sets " + cs + ": " + tryLaunch(c));
				}
			}
		}
	}
}
