package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.Locale;

import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import info.openrocket.core.util.TestLog;

/**
 * The Mach-box pitch-damping solver behind {@link SupersonicFinDamping} against exact linearised
 * supersonic theory.
 */
@Tag("slow") // Mach-box solves; run with -Pslow
public class MachBoxWingDampingTest {

	private static final int ROWS = 160;
	private static final int MIN_SPAN = 8;
	private static final int MAX_SPAN = 200;

	/**
	 * Derivatives of a rectangular wing of aspect ratio A at beta from the Mach-box functions, in
	 * Harmon's form: about the midchord, per q c / (2V) and alpha-dot c / (2V), body axes
	 * (lift positive, so -C_Z).
	 *
	 * @return { -C_Z,alpha, C_m,alpha, C_m,q, -C_Z,q, C_m,alpha-dot, -C_Z,alpha-dot }
	 */
	static double[] harmonForm(double aspect, double beta) {
		double betaA = beta * aspect;
		double m2 = 1 + beta * beta;
		double[] f = MachBoxWingDamping.derivatives(betaA, 0, 1, ROWS, MIN_SPAN, MAX_SPAN);
		double xcp = f[0];
		double tq0 = f[1];
		double pL = f[2];
		double pM = f[3];
		double gL = f[4];
		double gM = f[5];
		double cla = 4 / beta * f[6];
		double qL = pL + betaA * betaA * gL;
		double qM = pM + betaA * betaA * gM;
		double h = 0.5; // midchord, in chords behind the root leading edge
		// Steady incidence
		double cma = -cla * (xcp - h);
		// Pitch rate about h (per q c / V): local incidence q (x - h) / V
		double clqLE = cla * (pL + xcp);       // F0q / F0
		double cmqLE = cla * (tq0 - xcp * xcp); // -F1q / F0
		double clq = clqLE - h * cla;
		double cmq = cmqLE + h * (clqLE - (-cla * xcp)) - h * h * cla;
		// Alpha-dot (per alpha-dot c / V)
		double cladot = cla * (m2 * pL - qL) / (beta * beta);
		double cmadotLE = -cla * (m2 * pM - qM) / (beta * beta);
		double cmadot = cmadotLE + h * cladot;
		return new double[] { cla, cma, 2 * cmq, 2 * clq, 2 * cmadot, 2 * cladot };
	}

	/**
	 * Rectangular wings with the wing diagonals ahead of the tip Mach lines (beta A &gt;= 1): the
	 * closed forms of Harmon, "Stability derivatives at supersonic speeds of thin rectangular wings
	 * with diagonals ahead of tip Mach lines", NACA Report 925 (1949), Table II, longitudinal
	 * derivatives about the midchord, B = beta:
	 * <pre>
	 *   -C_Z,alpha     = (4 / B) (1 - 1 / (2 A B))
	 *   C_m,alpha      = 1 / (3 A B^2)
	 *   C_m,q          = -2 / (3 B)
	 *   -C_Z,q         = 2 / (3 A B^2)
	 *   C_m,alpha-dot  = (1 / (3 B^3)) (2 - (2 + B^2) / (A B))
	 *   -C_Z,alpha-dot = (1 / B^3) (-4 + (8 + 4 B^2) / (3 A B))
	 * </pre>
	 * per q c / 2V and alpha-dot c / 2V. The alpha-dot pair checks the first-order unsteady term,
	 * including its finite-span part; the pitch-rate pair the steady linearly varying downwash.
	 */
	@Test
	void rectangularWingMatchesHarmonReport925() {
		StringBuilder sb = new StringBuilder();
		double[][] cases = { { 2, 0.5 }, { 2, 1.0 }, { 2, 2.0 }, { 1, 1.0 }, { 1, 2.0 }, { 4, 0.5 }, { 4, 1.5 },
				{ 3, 0.75 } };
		for (double[] c : cases) {
			double a = c[0];
			double b = c[1];
			double[] mb = harmonForm(a, b);
			double[] exact = { 4 / b * (1 - 1 / (2 * a * b)), 1 / (3 * a * b * b), -2 / (3 * b), 2 / (3 * a * b * b),
					(2 - (2 + b * b) / (a * b)) / (3 * b * b * b), (-4 + (8 + 4 * b * b) / (3 * a * b)) / (b * b * b) };
			sb.append(String.format(Locale.US, "A %.1f B %.2f%n", a, b));
			String[] names = { "-CZa", "Cma", "Cmq", "-CZq", "Cmad", "-CZad" };
			for (int i = 0; i < 6; i++) {
				sb.append(String.format(Locale.US, "  %-6s exact %9.4f  mach-box %9.4f%n", names[i], exact[i], mb[i]));
			}
			// Tolerance relative to the largest term of the same family (some vanish, e.g. C_m,adot
			// at A B = (2 + B^2) / 2)
			double scaleF = Math.abs(exact[0]);
			double scaleM = Math.max(Math.abs(exact[2]), 1 / (3 * b * b * b));
			assertEquals(exact[0], mb[0], 0.005 * scaleF, "-CZa " + a + " " + b);
			assertEquals(exact[1], mb[1], 0.01 * scaleF, "Cma " + a + " " + b);
			assertEquals(exact[2], mb[2], 0.01 * scaleM, "Cmq " + a + " " + b);
			assertEquals(exact[3], mb[3], 0.01 * scaleF, "-CZq " + a + " " + b);
			assertEquals(exact[4], mb[4], 0.02 * scaleM, "Cmad " + a + " " + b);
			assertEquals(exact[5], mb[5], 0.02 * Math.abs(4 / (b * b * b)), "-CZad " + a + " " + b);
		}
		TestLog.println(sb);
	}
}
