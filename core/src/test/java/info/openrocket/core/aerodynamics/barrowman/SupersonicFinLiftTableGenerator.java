package info.openrocket.core.aerodynamics.barrowman;

import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

import org.junit.jupiter.api.Test;

/**
 * Regenerates the {@link SupersonicFinLift} table with {@link MachBoxWingLift}. Runs only when
 * the environment variable FIN_LIFT_TABLE_OUT names the file to write the Java array to, e.g.
 * <pre>
 *   FIN_LIFT_TABLE_OUT=/tmp/table.txt ./gradlew :core:test --tests '*SupersonicFinLiftTableGenerator'
 * </pre>
 */
public class SupersonicFinLiftTableGenerator {

	/** Target rows, least and most span boxes of the finer Mach-box solution of each node. */
	static final int ROWS = 200;
	static final int MIN_SPAN = 8;
	static final int MAX_SPAN = 300;

	@Test
	void generate() throws Exception {
		String out = System.getenv("FIN_LIFT_TABLE_OUT");
		if (out == null) {
			return;
		}
		double[] betaA = SupersonicFinLift.BETA_A;
		double[] aTan = SupersonicFinLift.A_TAN_LE;
		double[] taper = SupersonicFinLift.TAPER;
		ExecutorService pool = Executors.newFixedThreadPool(
				Integer.parseInt(System.getenv().getOrDefault("FIN_LIFT_TABLE_THREADS", "8")));
		List<Future<Double>> jobs = new ArrayList<>();
		for (double t : taper) {
			for (double a : aTan) {
				for (double b : betaA) {
					jobs.add(pool.submit(() -> MachBoxWingLift.betaCNaOver4(b, a, t, ROWS, MIN_SPAN, MAX_SPAN)));
				}
			}
		}
		try (PrintWriter w = new PrintWriter(out)) {
			int k = 0;
			w.println("\t/** beta CNa / 4 by taper ratio, A tan(Lambda_LE) and beta A (generated). */");
			w.println("\tstatic final double[][][] TABLE = {");
			for (double t : taper) {
				w.println(String.format(Locale.ROOT, "\t\t\t// taper %.1f", t));
				w.println("\t\t\t{");
				for (double a : aTan) {
					StringBuilder sb = new StringBuilder("\t\t\t\t\t{ ");
					for (int i = 0; i < betaA.length; i++) {
						sb.append(String.format(Locale.ROOT, "%.4f", jobs.get(k++).get()));
						sb.append(i < betaA.length - 1 ? ", " : " },");
					}
					w.println(sb);
				}
				w.println("\t\t\t},");
			}
			w.println("\t};");
		}
		pool.shutdown();
	}
}
