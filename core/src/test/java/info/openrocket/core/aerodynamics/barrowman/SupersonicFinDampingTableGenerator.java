package info.openrocket.core.aerodynamics.barrowman;

import java.io.File;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

import org.junit.jupiter.api.Test;

/**
 * Regenerates the {@link SupersonicFinDamping} tables with {@link MachBoxWingDamping}. Runs only
 * when the environment variable FIN_DAMPING_TABLE_OUT names the file to write the Java arrays to,
 * e.g.
 * <pre>
 *   FIN_DAMPING_TABLE_OUT=build/test-output/fin-damping-table.txt ./gradlew :core:test \
 *       --tests '*SupersonicFinDampingTableGenerator'
 * </pre>
 */
public class SupersonicFinDampingTableGenerator {

	/** Target rows, least and most span boxes of the finer Mach-box solution of each node. */
	static final int ROWS = 200;
	static final int MIN_SPAN = 8;
	static final int MAX_SPAN = 300;

	private static final String[] NAMES = { "XCP", "TQ0", "PL", "PM", "GL", "GM" };
	private static final String[] DOCS = {
			"x_cp: the steady center of pressure in root chords behind the root leading edge",
			"x_cp^2 - F1q / F0: the pitch-rate moment about the root leading edge, less the strip value",
			"P_L = (F0q - F1) / F0", "P_M = (F1q - F2) / F0", "G_L = (Q_L - P_L) / (beta A)^2",
			"G_M = (Q_M - P_M) / (beta A)^2" };

	@Test
	void generate() throws Exception {
		String out = System.getenv("FIN_DAMPING_TABLE_OUT");
		if (out == null) {
			return;
		}
		double[] betaA = SupersonicFinDamping.BETA_A;
		double[] aTan = SupersonicFinDamping.A_TAN_LE;
		double[] taper = SupersonicFinDamping.TAPER;
		ExecutorService pool = Executors.newFixedThreadPool(
				Integer.parseInt(System.getenv().getOrDefault("FIN_DAMPING_TABLE_THREADS", "8")));
		List<Future<double[]>> jobs = new ArrayList<>();
		for (double t : taper) {
			for (double a : aTan) {
				for (double b : betaA) {
					jobs.add(pool.submit(() -> MachBoxWingDamping.derivatives(b, a, t, ROWS, MIN_SPAN, MAX_SPAN)));
				}
			}
		}
		List<double[]> res = new ArrayList<>();
		for (Future<double[]> f : jobs) {
			res.add(f.get());
		}
		pool.shutdown();
		File file = new File(out);
		if (file.getParentFile() != null) {
			file.getParentFile().mkdirs();
		}
		try (PrintWriter w = new PrintWriter(file)) {
			for (int q = 0; q < NAMES.length; q++) {
				int k = 0;
				w.println("\t/** " + DOCS[q] + ", by taper ratio, A tan(Lambda_LE) and beta A (generated). */");
				w.println("\tstatic final double[][][] " + NAMES[q] + " = {");
				for (double t : taper) {
					w.println(String.format(Locale.ROOT, "\t\t\t// taper %.1f", t));
					w.println("\t\t\t{");
					for (int ia = 0; ia < aTan.length; ia++) {
						StringBuilder sb = new StringBuilder("\t\t\t\t\t{ ");
						for (int i = 0; i < betaA.length; i++) {
							// functions(): { xcp, Tq0, PL, PM, GL, GM, beta CNa / 4 }, in NAMES order
							sb.append(String.format(Locale.ROOT, "%.5f", res.get(k++)[q]));
							sb.append(i < betaA.length - 1 ? ", " : " },");
						}
						w.println(sb);
					}
					w.println("\t\t\t},");
				}
				w.println("\t};");
				w.println();
			}
		}
	}
}
