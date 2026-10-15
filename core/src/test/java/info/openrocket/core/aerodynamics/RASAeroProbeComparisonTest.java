package info.openrocket.core.aerodynamics;

import java.io.File;
import java.io.PrintWriter;
import java.util.Arrays;
import java.util.List;
import java.util.Map;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import info.openrocket.core.campaign.Campaign;
import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.LaunchLug;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.RailButton;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.Transition;

/**
 * ORP side of an input/output comparison with RASAero II: imports every comparison-case CDX1
 * (one-change-at-a-time variants of a baseline rocket) with ORP's own importer and tabulates
 * ORP's alpha-0 drag breakdown in RASAero's Run Test terms, so the two codes can be compared
 * term by term on identical inputs. RASAero II itself is only run through its user interface;
 * only its displayed outputs are compared. RASAERO_PROBE_DIR names the folder of case CDX1 files; output
 * {@code rasaero-probe-orp.tsv}. ORP_CAMPAIGN-gated.
 * <p>
 * Term mapping (ORP component term -> RASAero column): nose-cone + body + transition friction ->
 * BodyFriction; nose-cone pressure -> NoseConeWave (supersonic) or part of BodyPressure;
 * transition pressure -> OtherBodyWave; body and transition base -> BodyBase; fin friction (incl.
 * ORP's junction term) -> FinFriction (+ FinInterference in RASAero); fin pressure -> FinWave
 * (+ LE terms); fin base -> FinBase; rail buttons, lugs and other protuberances -> Protuberance.
 */
@Tag("campaign")
public class RASAeroProbeComparisonTest {

	static final double[] MACHS = { 0.3, 0.5, 0.8, 0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0 };

	@BeforeAll
	static void setup() {
		Campaign.requireEnabled();
		Campaign.installInjector();
	}

	@Test
	void probeCases() throws Exception {
		File dir = new File(Campaign.env("RASAERO_PROBE_DIR", ""));
		File[] files = dir.listFiles((d, n) -> n.endsWith(".CDX1"));
		if (files == null || files.length == 0) {
			throw new IllegalStateException("no CDX1 files in RASAERO_PROBE_DIR=" + dir);
		}
		Arrays.sort(files);
		List<String> rows = Campaign.parallel("probe", files.length, i -> evaluate(files[i]));
		try (PrintWriter w = Campaign.writer("rasaero-probe-orp.tsv")) {
			w.println("case\tmach\tCD\tBodyFriction\tNosePressure\tOtherBodyPressure\tBodyBase\tFinFriction\tFinPressure"
					+ "\tFinBase\tProtuberance\tCNa\tXcp_in\tRefDiam_in\twarnings");
			rows.forEach(w::print);
		}
	}

	static String evaluate(File f) {
		String id = f.getName().replace(".CDX1", "");
		StringBuilder out = new StringBuilder();
		try {
			OpenRocketDocument doc = new GeneralRocketLoader(f).load();
			Rocket rocket = doc.getRocket();
			FlightConfiguration cfg = rocket.getSelectedConfiguration();
			BarrowmanCalculator calc = new BarrowmanCalculator();
			for (double m : MACHS) {
				FlightConditions fc = new FlightConditions(cfg);
				fc.setMach(m);
				fc.setAOA(0);
				WarningSet ws = new WarningSet();
				Map<RocketComponent, AerodynamicForces> map = calc.getForceAnalysis(cfg, fc, ws);
				double[] t = new double[8];
				double cd = Double.NaN;
				for (Map.Entry<RocketComponent, AerodynamicForces> e : map.entrySet()) {
					RocketComponent c = e.getKey();
					// the force analysis holds one instance (one fin, one button); the total counts all
					double k = c.getInstanceCount();
					AerodynamicForces a = e.getValue();
					if (c instanceof Rocket) {
						cd = a.getCD();
					} else if (c instanceof NoseCone) {
						t[0] += k * a.getFrictionCD();
						t[1] += k * a.getPressureCD();
						t[3] += k * a.getBaseCD();
					} else if (c instanceof Transition) {
						t[0] += k * a.getFrictionCD();
						t[2] += k * a.getPressureCD();
						t[3] += k * a.getBaseCD();
					} else if (c instanceof BodyTube) {
						t[0] += k * a.getFrictionCD();
						t[2] += k * a.getPressureCD();
						t[3] += k * a.getBaseCD();
					} else if (c instanceof FinSet) {
						t[4] += k * a.getFrictionCD();
						t[5] += k * a.getPressureCD();
						t[6] += k * a.getBaseCD();
					} else if (c instanceof RailButton || c instanceof LaunchLug) {
						t[7] += k * a.getCD();
					}
				}
				AerodynamicForces total = calc.getAerodynamicForces(cfg, fc, new WarningSet());
				out.append(Campaign.fmt("%s\t%.3f\t%.5f\t%.5f\t%.5f\t%.5f\t%.5f\t%.5f\t%.5f\t%.5f\t%.5f\t%.4f\t%.3f\t%.4f\t%s%n",
						id, m, cd, t[0], t[1], t[2], t[3], t[4], t[5], t[6], t[7], total.getCP().getWeight(),
						total.getCP().getX() / 0.0254, fc.getRefLength() / 0.0254, ws.toString().replace('\t', ' ')
								.replace('\n', ' ')));
			}
		} catch (Throwable e) {
			out.append(id).append("\tERROR\t").append(e).append('\n');
		}
		return out.toString();
	}
}
