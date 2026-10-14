package info.openrocket.core.aerodynamics.barrowman;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import info.openrocket.core.util.TestLog;

/**
 * The area-rule thickness wave drag of {@link FinThicknessWaveDrag} against linear theory's
 * exact results and charts, and against measured wave drag of delta wings.
 * <ul>
 * <li>Linear theory: Bishop and Cane, "Charts of the Theoretical Wave Drag of Wings at Zero Lift",
 * ARC C.P. 313 (1956). Section 3.13: for A sqrt(M^2 - 1) &gt; 1 a rectangular wing has the
 * two-dimensional drag C_D = tau^2 / (m (1 - m) beta); an untapered swept wing whose tip Mach cones
 * do not reach the root has that of the infinite swept wing, tau^2 / (m (1 - m) sqrt(beta^2 -
 * tan^2 Lambda)). Figs. 2(d) and 4(a): C_D / (A tau^2) against A beta for double-wedge wings
 * (m = 0.5) of taper 0 and 0.5, read from the charts.</li>
 * <li>Measured: NACA RM L55D13 (Henderson 1955), seven 6 % rhombic-section delta wings in the
 * Langley 9-inch tunnel at M 1.62, 1.93 and 2.41.</li>
 * </ul>
 */
public class FinThicknessWaveDragTest {

	private static final double[] DOUBLE_WEDGE_FRACTION = { 0, 0.5, 1 };
	private static final double[] DOUBLE_WEDGE_THICKNESS = { 0, 1, 0 };

	/**
	 * Panel of a straight-tapered wing with streamwise tips in C.P. 313's notation (Fig. 1a):
	 * aspect ratio A of the two-panel wing, taper ratio lambda, half-chord sweep tan(Lambda_1/2),
	 * double wedge with its ridge at the fraction m of the chord, thickness ratio tau.
	 */
	private static FinThicknessWaveDrag cp313Wing(double aspectRatio, double taper, double tanHalf, double m,
			double tau) {
		double cr = 1.0;
		double ct = taper * cr;
		double b = aspectRatio * (cr + ct) / 4;
		double[] y = { 0, b };
		double[] lead = { 0, cr / 2 + b * tanHalf - ct / 2 };
		double[] trail = { cr, cr / 2 + b * tanHalf + ct / 2 };
		return FinThicknessWaveDrag.scaledSection(y, lead, trail, tau, new double[] { 0, m, 1 },
				DOUBLE_WEDGE_THICKNESS, Double.NaN);
	}

	/** Delta wing, leading edge swept lambdaLe, unswept trailing edge, ridge at fraction p. */
	private static FinThicknessWaveDrag delta(double lambdaLe, double p, double tau) {
		double cr = 1.0;
		double b = cr / Math.tan(Math.toRadians(lambdaLe));
		return FinThicknessWaveDrag.scaledSection(new double[] { 0, b }, new double[] { 0, cr },
				new double[] { cr, cr }, tau, new double[] { 0, p, 1 }, DOUBLE_WEDGE_THICKNESS, Double.NaN);
	}

	@Test
	public void rectangularWingHasTheTwoDimensionalDrag() {
		double tau = 0.05;
		FinThicknessWaveDrag wing = cp313Wing(4.0, 1.0, 0.0, 0.5, tau);
		for (double mach : new double[] { 1.3, 1.5, 2.0, 3.0, 5.0 }) {
			double beta = Math.sqrt(mach * mach - 1);
			double exact = tau * tau / (0.25 * beta);
			assertEquals(exact, wing.linearPlanformCD(beta), 0.015 * exact, "M " + mach);
		}
	}

	@Test
	public void sweptUntaperedWingHasTheInfiniteSweptWingDrag() {
		double tau = 0.05;
		double aspectRatio = 4.0;
		for (double tanSweep : new double[] { 0.5, 1.0 }) {
			FinThicknessWaveDrag wing = cp313Wing(aspectRatio, 1.0, tanSweep, 0.3, tau);
			for (double mach : new double[] { 2.5, 3.5 }) {
				double beta = Math.sqrt(mach * mach - 1);
				// C.P. 313 Section 3.13 holds for A beta > A tan(Lambda) + 2
				assertTrue(aspectRatio * beta > aspectRatio * tanSweep + 2, "premise");
				double exact = tau * tau / (0.3 * 0.7) / Math.sqrt(beta * beta - tanSweep * tanSweep);
				assertEquals(exact, wing.linearPlanformCD(beta), 0.015 * exact, "tan " + tanSweep + " M " + mach);
			}
		}
	}

	@Test
	public void taperedWingsFollowTheCp313Charts() {
		double tau = 0.05;
		// {lambda, A tan(Lambda_1/2), A beta, C_D / (A tau^2) read from C.P. 313}
		double[][] chart = {
				// Fig. 4(a), lambda 0.5: the leading edge's kink at A beta = 1.38, the peak where it is
				// sonic (A beta = 2), and the fall beyond
				{ 0.5, 2, 1.38, 1.67 }, { 0.5, 2, 2.0, 2.28 }, { 0.5, 2, 3.0, 1.72 }, { 0.5, 2, 7.0, 0.60 },
				// Fig. 2(d), lambda 0 (delta-like, swept trailing edge)
				{ 0, 4, 0.5, 0.48 }, { 0, 4, 2.05, 0.75 }, { 0, 4, 3.0, 0.79 }, { 0, 4, 4.0, 1.30 }, { 0, 4, 7.0, 0.72 },
		};
		double aspectRatio = 2.0;
		for (double[] row : chart) {
			FinThicknessWaveDrag wing = cp313Wing(aspectRatio, row[0], row[1] / aspectRatio, 0.5, tau);
			double beta = row[2] / aspectRatio;
			double model = wing.linearPlanformCD(beta) / (aspectRatio * tau * tau);
			TestLog.printf("C.P. 313 lambda %.1f A tan %.0f A beta %.2f: chart %.3f model %.3f%n", row[0], row[1],
					row[2], row[3], model);
			assertEquals(row[3], model, 0.06 * row[3], "lambda " + row[0] + " A beta " + row[2]);
		}
	}

	/**
	 * NACA RM L55D13 constant-thickness (B) wings: semi-apex angle, ridge position r from the
	 * trailing edge (Table I), Reynolds number on the MAC at M 1.62, 1.93, 2.41 (p. 5), and the
	 * minimum drag coefficient read from Figs. 4-6 (each within about 0.0003).
	 */
	private static final double[][] L55D13 = {
			{ 19 + 56 / 60.0, 0.80, 4.32e6, 4.51e6, 3.92e6, 0.0117, 0.0129, 0.0134 },
			{ 16 + 57 / 60.0, 0.45, 4.45e6, 4.70e6, 4.04e6, 0.0125, 0.0117, 0.0100 },
			{ 23 + 8 / 60.0, 0.80, 4.09e6, 4.29e6, 3.72e6, 0.0139, 0.0145, 0.0148 },
			{ 23 + 6 / 60.0, 0.75, 4.09e6, 4.29e6, 3.72e6, 0.0138, 0.0142, 0.0134 },
			{ 23 + 8 / 60.0, 0.60, 4.09e6, 4.29e6, 3.72e6, 0.0145, 0.0126, 0.0115 },
			{ 17.0, 0.90, 4.45e6, 4.70e6, 4.04e6, 0.0131, 0.0129, 0.0133 },
			{ 42 + 18 / 60.0, 0.50, 2.61e6, 2.74e6, 2.36e6, 0.0174, 0.0142, 0.0107 },
	};
	private static final double[] L55D13_MACH = { 1.62, 1.93, 2.41 };

	/**
	 * Friction of a delta wing on its planform area, both surfaces, as Henderson took it (p. 6):
	 * laminar (Blasius, 1.328 / sqrt(Re)) ahead of the ridge line and turbulent behind it, the
	 * turbulent part from the Prandtl-Schlichting law 0.455 / (log10 Re)^2.58 less its value over
	 * the laminar run, reduced for compressibility by the Frankl-Voishel factor
	 * (1 + 0.2 r M^2)^-0.467, r = 0.89.
	 */
	private static double deltaFriction(double ridge, double reMac, double mach) {
		int n = 400;
		double comp = Math.pow(1 + 0.2 * 0.89 * mach * mach, -0.467);
		double sum = 0;
		for (int i = 0; i < n; i++) {
			double c = 1 - (i + 0.5) / n; // local chord over root chord
			double reC = reMac * c / (2.0 / 3.0);
			double reT = ridge * reC;
			double laminar = 1.328 / Math.sqrt(reT) * ridge;
			double turbulent = (0.455 / Math.pow(Math.log10(reC), 2.58) - 0.455 / Math.pow(Math.log10(reT), 2.58) * ridge)
					* comp;
			sum += (laminar + turbulent) * c;
		}
		return 2 * (sum / n) / 0.5;
	}

	@Test
	public void deltaWingsOfRmL55D13() {
		double tau = 0.06;
		double modelError = 0;
		double linearError = 0;
		double simpleSweepError = 0;
		int count = 0;
		for (double[] w : L55D13) {
			double lambda = 90 - w[0];
			double p = 1 - w[1];
			FinThicknessWaveDrag wing = delta(lambda, p, tau);
			for (int j = 0; j < 3; j++) {
				double mach = L55D13_MACH[j];
				double beta = Math.sqrt(mach * mach - 1);
				double measured = w[5 + j] - deltaFriction(p, w[2 + j], mach);
				double model = wing.planformCD(beta);
				double linear = wing.linearPlanformCD(beta);
				double simpleSweep = (1 / p + 1 / (1 - p)) * tau * tau
						* FinSetCalc.sweptWaveDragFactor(beta, Math.cos(Math.toRadians(lambda))) / beta;
				TestLog.printf("L55D13 Lambda %.1f ridge %.2f M %.2f: wave %.4f, model %.4f, linear %.4f, "
						+ "simple sweep %.4f%n", lambda, p, mach, measured, model, linear, simpleSweep);
				modelError += Math.abs(model / measured - 1);
				linearError += Math.abs(linear / measured - 1);
				simpleSweepError += Math.abs(simpleSweep / measured - 1);
				count++;
			}
		}
		modelError /= count;
		linearError /= count;
		simpleSweepError /= count;
		TestLog.printf("L55D13 mean |error|: model %.3f, unsmoothed linear theory %.3f, simple sweep %.3f%n",
				modelError, linearError, simpleSweepError);
		assertTrue(modelError < 0.12, "model mean error " + modelError);
		assertTrue(modelError < 0.7 * simpleSweepError, "model " + modelError + " vs simple sweep " + simpleSweepError);
		assertTrue(modelError < linearError, "the edge-sonic averaging should help: " + modelError + " vs " + linearError);
	}

	@Test
	public void continuousInMach() {
		// Delta wing with its ridge and leading edge both crossing sonic in the range
		FinThicknessWaveDrag wing = delta(66.9, 0.2, 0.06);
		double prev = wing.planformCD(Math.sqrt(1.2 * 1.2 - 1));
		double prevSlope = Double.NaN;
		for (double mach = 1.201; mach < 4.0; mach += 0.001) {
			double cd = wing.planformCD(Math.sqrt(mach * mach - 1));
			double slope = (cd - prev) / 0.001;
			assertTrue(Math.abs(cd - prev) < 2e-5, "step at M " + mach + ": " + (cd - prev));
			if (!Double.isNaN(prevSlope)) {
				assertTrue(Math.abs(slope - prevSlope) < 0.02, "slope step at M " + mach);
			}
			prev = cd;
			prevSlope = slope;
		}
	}
}
