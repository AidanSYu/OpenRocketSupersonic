package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/**
 * The linear-theory fin pitch-damping table {@link SupersonicFinDamping}.
 */
public class SupersonicFinDampingTest {

	/**
	 * Rectangular wings between the table nodes against Harmon's closed forms (NACA Report 925,
	 * Table II), about a pitch centre x_p root chords behind the leading edge. With the strip
	 * value -C_L,alpha (x_cp - x_p)^2 per q c / V the table terms give
	 * <pre>
	 *   C_m,q(x_p) + C_m,alpha-dot(x_p) = C_L,alpha [-(x_cp - x_p)^2 + q term + alpha-dot term]
	 * </pre>
	 * Harmon's derivatives about the midchord, C_m,q = -2 / (3B), C_m,adot = (2 - (2 + B^2) /
	 * (A B)) / (3 B^3), -C_Z,q = 2 / (3 A B^2), -C_Z,adot = (-4 + (8 + 4 B^2) / (3 A B)) / B^3 per
	 * q c / 2V, with C_L,alpha = (4 / B)(1 - 1 / (2 A B)) and C_m,alpha = 1 / (3 A B^2), are moved
	 * to x_p by the usual axis transfer.
	 */
	@Test
	void tableReproducesHarmonRectangularWings() {
		double worst = 0;
		String at = "";
		for (double a : new double[] { 1.3, 2.0, 3.3, 5.0 }) {
			for (double b : new double[] { 0.8, 1.15, 1.7, 2.6 }) {
				if (a * b < 1.05) {
					continue;
				}
				for (double xp : new double[] { -4.0, -1.5, 0.0, 0.5 }) {
					double cla = 4 / b * (1 - 1 / (2 * a * b));
					double cma = 1 / (3 * a * b * b); // about the midchord, per rad
					// Harmon's derivatives per q c / V about the midchord, then moved to x_p:
					double h = 0.5 - xp; // distance from x_p back to the midchord, chords
					double cmqMid = -1 / (3 * b);
					double czqMid = -1 / (3 * a * b * b); // C_Z,q (lift negative)
					double cmadMid = (2 - (2 + b * b) / (a * b)) / (6 * b * b * b);
					double czadMid = -(-4 + (8 + 4 * b * b) / (3 * a * b)) / (2 * b * b * b);
					// Lift L = -C_Z; moment about x_p of a force at the midchord: Cm_p = Cm_mid - h L.
					// Pitch about x_p: incidence q (x - x_p) / V = q (x - 1/2) / V + q h / V.
					double clqP = -czqMid + h * cla;
					double cmqP = cmqMid + h * cma - h * clqP;
					double cmadP = cmadMid - h * (-czadMid);
					double exact = cmqP + cmadP;
					double[] t = SupersonicFinDamping.chordTerms(b, a, 0, 1, xp);
					double xcp = 0.5 - cma / cla;
					double model = cla * (-(xcp - xp) * (xcp - xp) + t[0] + t[1]);
					double err = Math.abs(model - exact) / Math.max(Math.abs(exact), cla * 0.25);
					if (err > worst) {
						worst = err;
						at = String.format("A %.1f B %.2f x_p %.1f: exact %.4f table %.4f", a, b, xp, exact, model);
					}
				}
			}
		}
		assertTrue(worst < 0.02, "worst " + at);
	}

	/**
	 * Linear theory damps in pitch rate about every pitch centre: per 2 C_N,alpha (c_r / d)^2 the q
	 * derivative -(x_cp - x_p)^2 + T_q0 + P_L x_p is a quadratic in x_p whose largest value
	 * T_q0 + P_L x_cp + P_L^2 / 4 must be negative (the pitch-rate moment about x_p is minus the
	 * pressure drag of the planform cambered to the downwash q (x - x_p), which is not negative;
	 * Heaslet &amp; Spreiter, NACA Report 1119; R. T. Jones, J. Aeronaut. Sci. 18, 1951). Checked on
	 * the interpolated table well between and beyond its nodes, and for the chord terms taken about
	 * a model center of pressure away from the table's own: the shift moves the quadratic without
	 * changing its peak.
	 */
	@Test
	void pitchRateTermDampsForEveryPitchCentre() {
		double worst = Double.NEGATIVE_INFINITY;
		String at = "";
		for (double taper = 0; taper <= 1.2; taper += 0.05) {
			for (double aTan = 0; aTan <= 9; aTan += 0.25) {
				for (double betaA = 0.05; betaA <= 25; betaA *= 1.15) {
					double[] f = SupersonicFinDamping.functions(betaA, aTan, taper);
					double peak = f[0] + f[1] * f[5] + f[1] * f[1] / 4;
					if (peak > worst) {
						worst = peak;
						at = String.format("taper %.2f A tan %.2f beta A %.3f", taper, aTan, betaA);
					}
				}
			}
		}
		assertTrue(worst < -0.02, "largest pitch-rate quadratic " + worst + " at " + at);

		// A free-form fin read as a taper-0 trapezoid with its strip CP 0.25 root chords behind the
		// trapezoid's: strip plus chord term about any pitch centre stays damping
		double beta = 0.4583;
		double aspect = 1.134;
		double xcpModel = SupersonicFinDamping.functions(beta * aspect, 0.4067, 0)[5] + 0.25;
		for (double xp = -3; xp <= 3; xp += 0.01) {
			double[] t = SupersonicFinDamping.chordTerms(beta, aspect, 0.4067, 0, xp, xcpModel);
			double q = -(xcpModel - xp) * (xcpModel - xp) + t[0];
			final double x = xp;
			assertTrue(q < 0, () -> "pitch-rate term " + q + " at x_p " + x);
		}
	}

	/** With the table's own center of pressure the CP-relative chord terms are the plain ones. */
	@Test
	void chordTermsAboutTheTableCPAreThePlainOnes() {
		double[] f = SupersonicFinDamping.functions(1.7, 1.3, 0.35);
		double[] plain = SupersonicFinDamping.chordTerms(1.7 / 2.1, 2.1, 1.3, 0.35, -2.4);
		double[] cp = SupersonicFinDamping.chordTerms(1.7 / 2.1, 2.1, 1.3, 0.35, -2.4, f[5]);
		assertEquals(plain[0], cp[0], 1e-12);
		assertEquals(plain[1], cp[1], 1e-12);
	}

	/** Large beta A: the two-dimensional values T_q0 = -1/12 and P = 0 (Garrick & Rubinow). */
	@Test
	void largeBetaAIsTwoDimensional() {
		double[] f = SupersonicFinDamping.functions(20, 0, 1);
		assertEquals(-1.0 / 12, f[0], 0.01);
		assertEquals(0, f[1], 0.03);
		assertEquals(0, f[2], 0.03);
		// (beta A)^2 G -> Q: 1/2 for the lift, 1/3 for the moment
		assertEquals(0.5, 400 * f[3], 0.03);
		assertEquals(1.0 / 3, 400 * f[4], 0.03);
		// and the center of pressure at the midchord
		assertEquals(0.5, f[5], 0.01);
	}

	/** The interpolated table against fresh Mach-box solutions between its nodes. */
	@Test
	@Tag("slow")
	void tableInterpolatesTheMachBoxSolution() {
		double worst = 0;
		String at = "";
		for (double betaA : new double[] { 1.4, 2.25, 4.5 }) {
			for (double aTan : new double[] { 0.25, 1.25, 2.25 }) {
				for (double taper : new double[] { 0.3, 0.7 }) {
					double[] table = SupersonicFinDamping.functions(betaA, aTan, taper);
					double[] box = MachBoxWingDamping.derivatives(betaA, aTan, taper, 120, 8, 120);
					// Compare the combined terms for a fin 3 chords behind the pivot at M = 1.5
					double beta = Math.sqrt(1.25);
					double a = betaA / beta;
					double qT = table[0] - 3 * table[1];
					double qB = box[1] - 3 * box[2];
					double adT = -table[2] + a * a * table[4] - 3 * (table[1] - a * a * table[3]);
					double adB = -box[3] + a * a * box[5] - 3 * (box[2] - a * a * box[4]);
					double err = Math.max(Math.abs(qT - qB), Math.abs(adT - adB)) / 9.0;
					if (err > worst) {
						worst = err;
						at = String.format("beta A %.2f A tan %.2f taper %.1f: q %.4f/%.4f adot %.4f/%.4f", betaA, aTan,
								taper, qT, qB, adT, adB);
					}
				}
			}
		}
		assertTrue(worst < 0.01, "worst " + at);
	}
}
