package info.openrocket.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.io.File;
import java.util.List;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceLock;

import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.simulation.FlightData;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.TestLog;
import info.openrocket.core.util.TestRepo;

/**
 * Regression lock: single-case guards for the Raven and A-601 Kinsel ascent
 * overshoots that two April 2026 drag fixes reduced.
 * <p>
 * Both outliers moved in the predicted direction:
 * <ul>
 *   <li>Raven: +27.45 % → +24.22 %, closed by the Hart RM L52E06 re-anchor of
 *       the transonic base-drag polynomial (2026-04-17).</li>
 *   <li>A-601 Kinsel: +35.13 % → +28.14 %, closed by the removal of the
 *       Lamb-Oberkampf Reynolds correction (2026-04) and the same Hart
 *       re-anchor.</li>
 * </ul>
 * <p>
 * Those values were measured in the test atmosphere that was later found to
 * be 8-14 % too dense (see SimVRealBenchmarkTest); in the corrected launch-site
 * atmosphere both flights sit well below the gates. The gates are kept as
 * coarse guards: a change that pushes either flight back above them has
 * re-introduced the transonic or supersonic base-drag errors these fixes
 * removed.
 * <p>
 * Gate policy: the April 2026 value plus a few points of headroom
 * (digitization scatter plus small simulation noise). The April 2026 values
 * are in paper/data/csv/corpus_summary_frozen_2026_04_17.csv.
 * <p>
 * Runtime: each test runs a single rocket simulation, ~30–60 s.
 */
@ResourceLock("AERO_CPU_HEAVY")
public class ClosedOutlierRegressionTest extends BaseTestCase {

    private static final String SIMVREAL_DIR = "simvreal/RasAero Sims";
    private static final double FT_PER_METER = 3.28084;

    /** Raven value after the Hart re-anchor (April 2026) was +24.22 %. Gate at +27 %
     *  (≈ +2.8 pp headroom) so a revert of either fix trips. */
    private static final double RAVEN_GATE_PCT = 27.0;
    private static final double RAVEN_REAL_FT = 8815.0;

    /** Kinsel value after both fixes (April 2026) was +28.14 %. Gate at +33 %
     *  (≈ +4.9 pp headroom; tighter than the earlier +35.13 % so any
     *  partial revert of either fix that pushes above +33 % trips). */
    private static final double KINSEL_GATE_PCT = 33.0;
    private static final double KINSEL_REAL_FT = 42771.0;

    @BeforeAll
    static void setup() {
        // Reuse the SimVRealBenchmarkTest motor-cache preloading so shared
        // RASP motor curves (P4935 for Kinsel, motor set referenced by
        // Raven's CDX1) resolve at loader time.
        SimVRealBenchmarkTest.setup();
    }

    /**
     * Raven (Baro truth 8,815 ft, RASAero 9,332 ft, transonic min-dia,
     * peak Mach 1.108). The Hart RM L52E06 re-anchor of the transonic
     * base-drag polynomial (2026-04-17) closed it from +27.5 % to +24.2 %.
     * <p>
     * This gate protects that closure. Reverting BASE_BLEND_HIGH to 1.30
     * or removing the M=1.30 Hart mid anchor would push Raven back past
     * +27 % and trip this test.
     */
    @Test
    void ravenStaysBelowGate() throws Exception {
        double errPct = simulateApogeeErrorPct("Raven.CDX1", RAVEN_REAL_FT);
        assertTrue(errPct <= RAVEN_GATE_PCT,
                String.format("Raven apogee error %+.2f %% exceeds the gate +%.1f %%. "
                                + "The April 2026 value was +24.22 %%. A failure here "
                                + "implies the Hart-anchored transonic base-drag polynomial "
                                + "was partially reverted.",
                        errPct, RAVEN_GATE_PCT));
    }

    /**
     * A-601 Kinsel (GPS truth 42,771 ft, RASAero 41,098 ft, supersonic
     * fin-can, peak Mach 2.29). Removing the Lamb-Oberkampf Reynolds
     * correction closed it from +35.1 % to +33.0 %, then the Hart re-anchor
     * closed another 1.7 pp to +31.3 % (diagnostic harness) / +28.1 %
     * (benchmark harness). The two harnesses differ in their simulation
     * settings; both are correct.
     * <p>
     * This gate protects both fixes. Reverting either would push Kinsel
     * past +33 % and trip this test. Gate also guards the MAXTIME margin:
     * the ground hit before both fixes was 1198 s (2-second slack against the
     * 1200 s cap); after them it is 1166 s (safer).
     */
    @Test
    void kinselStaysBelowGate() throws Exception {
        double errPct = simulateApogeeErrorPct("Kinsel_P4935_A-601_Rocket.CDX1", KINSEL_REAL_FT);
        assertTrue(errPct <= KINSEL_GATE_PCT,
                String.format("Kinsel apogee error %+.2f %% exceeds the gate +%.1f %%. "
                                + "The April 2026 value (benchmark harness) was +28.14 %%. "
                                + "A failure here implies either the Reynolds-correction "
                                + "removal or the Hart polynomial was partially reverted, or a "
                                + "new code path re-introduced a supersonic base-drag reduction.",
                        errPct, KINSEL_GATE_PCT));
    }

    /**
     * Shared helper: load a CDX1 from the SimVReal corpus, run its first
     * simulation to completion, and return the signed apogee error
     * percent relative to the real flight apogee in feet.
     */
    private double simulateApogeeErrorPct(String cdx1Name, double realAltitudeFt) throws Exception {
        File simvrealDir = findSimVRealDir();
        assumeTrue(simvrealDir != null, "SimVReal directory not found");
        File cdx1 = new File(simvrealDir, cdx1Name);
        assertTrue(cdx1.exists(), "CDX1 file not found: " + cdx1.getAbsolutePath());

        GeneralRocketLoader loader = new GeneralRocketLoader(cdx1);
        OpenRocketDocument doc = loader.load();
        List<Simulation> sims = doc.getSimulations();
        assertFalse(sims.isEmpty(), "No simulations in " + cdx1Name);

        Simulation sim = sims.get(0);
        sim.getOptions().setTimeStep(0.05);
        sim.getOptions().setMaximumStepAngle(Math.toRadians(3));
        sim.getOptions().setMaxSimulationTime(2400);
        sim.getOptions().setRandomSeed(SimVRealBenchmarkTest.BENCHMARK_RANDOM_SEED);

        final RuntimeException[] thrown = new RuntimeException[1];
        Thread simThread = new Thread(() -> {
            try {
                sim.simulate();
            } catch (RuntimeException e) {
                thrown[0] = e;
            } catch (Exception e) {
                thrown[0] = new RuntimeException(e);
            }
        });
        simThread.start();
        simThread.join(300_000);  // 5-minute per-case timeout
        if (simThread.isAlive()) {
            simThread.interrupt();
            throw new IllegalStateException("Simulation timed out for " + cdx1Name);
        }
        if (thrown[0] != null) {
            throw thrown[0];
        }

        FlightData data = sim.getSimulatedData();
        assertNotNull(data, "No flight data for " + cdx1Name);
        assertTrue(data.getBranchCount() > 0, "No flight branches for " + cdx1Name);

        double orpApogeeFt = data.getMaxAltitude() * FT_PER_METER;
        double errPct = 100.0 * (orpApogeeFt - realAltitudeFt) / realAltitudeFt;
        TestLog.printf("  ClosedOutlierRegressionTest %s: ORP=%.0f ft real=%.0f ft err=%+.2f%%%n",
                cdx1Name, orpApogeeFt, realAltitudeFt, errPct);
        return errPct;
    }

    private static File findSimVRealDir() {
        return TestRepo.find(SIMVREAL_DIR);
    }
}
