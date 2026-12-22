package info.openrocket.core.aerodynamics.barrowman;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import info.openrocket.core.util.MathUtil;

/**
 * Wave drag of boattails, M 1.3-10, from Euler solutions (scripts/numerical-wind-tunnel, run_boattails.py and
 * run_curved_boattails.py) behind a tangent ogive of fineness 4 and a cylinder of 5 diameters
 * ({@link #REFERENCE_NOSE_LENGTH}, {@link #REFERENCE_CYLINDER_LENGTH}).
 * <p>
 * Profiles r / R = 1 - (1 - d_b) (a s + (1 - a) s^2), s = 0-1 along the boattail: a = 1 is a cone, 0 a parabola
 * tangent to the cylinder. The table holds the drag divided by that of a two-dimensional Prandtl-Meyer
 * expansion to the local slope along the whole boattail. The ratio is 1 for a vanishingly short boattail, where
 * the flow does not yet feel that the body is round, and falls with length as it recompresses. Mean angles
 * 2.5-15 deg, base / fore diameter 0.35-0.95; held beyond, with the ratio 1 at diameter ratio 1.
 */
final class BoattailWaveDragTable {

	/** Length of the ogive and of the cylinder ahead of the tabulated boattails, in body radii. */
	static final double REFERENCE_NOSE_LENGTH = 8;
	static final double REFERENCE_CYLINDER_LENGTH = 10;

	private static final String RESOURCE = "boattail-wave-drag.csv";
	/** Points of the Prandtl-Meyer integral over the slope distribution (midpoint rule). */
	private static final int SLOPE_POINTS = 8;

	private static final double[] MACH;
	private static final double[] ANGLE;
	/** Diameter ratios, ascending, closed by 1. */
	private static final double[] DIAMETER;
	private static final double[] CURVE;
	/** Drag ratio [curvature][Mach][angle][diameter ratio]. */
	private static final double[][][][] RATIO;

	static {
		List<double[]> rows = new ArrayList<>();
		try (InputStream in = BoattailWaveDragTable.class.getResourceAsStream(RESOURCE)) {
			if (in == null) {
				throw new IllegalStateException("Missing resource " + RESOURCE);
			}
			BufferedReader reader = new BufferedReader(new InputStreamReader(in, StandardCharsets.US_ASCII));
			for (String line = reader.readLine(); line != null; line = reader.readLine()) {
				if (!line.isEmpty() && line.charAt(0) != '#' && !line.startsWith("mach")) {
					rows.add(Arrays.stream(line.split(",")).mapToDouble(Double::parseDouble).toArray());
				}
			}
		} catch (IOException e) {
			throw new IllegalStateException("Cannot read " + RESOURCE, e);
		}
		MACH = axis(rows, 0);
		ANGLE = axis(rows, 1);
		double[] d = axis(rows, 2);
		DIAMETER = Arrays.copyOf(d, d.length + 1);
		DIAMETER[d.length] = 1.0;
		CURVE = axis(rows, 3);
		RATIO = new double[CURVE.length][MACH.length][ANGLE.length][DIAMETER.length];
		for (double[][][] c : RATIO) {
			for (double[][] m : c) {
				for (double[] t : m) {
					t[d.length] = 1.0;
				}
			}
		}
		for (double[] r : rows) {
			double full = planarDragCoefficient(r[0], Math.tan(Math.toRadians(r[1])), r[3]) * (1 - r[2] * r[2]);
			RATIO[Arrays.binarySearch(CURVE, r[3])][Arrays.binarySearch(MACH, r[0])][Arrays.binarySearch(ANGLE, r[1])]
					[Arrays.binarySearch(DIAMETER, r[2])] = r[4] / full;
		}
	}

	private BoattailWaveDragTable() {
	}

	private static double[] axis(List<double[]> rows, int column) {
		return rows.stream().mapToDouble(r -> r[column]).distinct().sorted().toArray();
	}

	/**
	 * Drag of the boattail divided by q and the annulus area.
	 *
	 * @param mach          Mach number, at least 1
	 * @param slope         mean slope, (fore - aft radius) / length
	 * @param diameterRatio base / fore diameter
	 * @param curve         initial slope over mean slope, 0-1
	 */
	static double annulusDragCoefficient(double mach, double slope, double diameterRatio, double curve) {
		double m = MathUtil.clamp(mach, MACH[0], MACH[MACH.length - 1]);
		double deg = MathUtil.clamp(Math.toDegrees(Math.atan(slope)), ANGLE[0], ANGLE[ANGLE.length - 1]);
		double db = MathUtil.clamp(diameterRatio, DIAMETER[0], 1.0);
		double a = MathUtil.clamp(curve, CURVE[0], CURVE[CURVE.length - 1]);
		int c = cell(CURVE, a);
		int i = cell(MACH, m);
		int j = cell(ANGLE, deg);
		int k = cell(DIAMETER, db);
		double wc = (a - CURVE[c]) / (CURVE[c + 1] - CURVE[c]);
		double wi = (m - MACH[i]) / (MACH[i + 1] - MACH[i]);
		double wj = (deg - ANGLE[j]) / (ANGLE[j + 1] - ANGLE[j]);
		double wk = (db - DIAMETER[k]) / (DIAMETER[k + 1] - DIAMETER[k]);
		double ratio = 0;
		for (int corner = 0; corner < 8; corner++) {
			int p = corner & 1;
			int q = corner >> 1 & 1;
			int r = corner >> 2;
			double[] t = RATIO[c + p][i + q][j + r];
			ratio += (p == 0 ? 1 - wc : wc) * (q == 0 ? 1 - wi : wi) * (r == 0 ? 1 - wj : wj)
					* ((1 - wk) * t[k] + wk * t[k + 1]);
		}
		return planarDragCoefficient(mach, slope, a) * ratio;
	}

	/** Drag of a short boattail on its annulus: -Cp of a Prandtl-Meyer turn to the local slope, area averaged. */
	private static double planarDragCoefficient(double mach, double slope, double curve) {
		if (curve >= 1) {
			return -BoattailBasePressure.expansionCp(mach, Math.atan(slope));
		}
		double sum = 0;
		for (int n = 0; n < SLOPE_POINTS; n++) {
			double relative = curve + 2 * (1 - curve) * (n + 0.5) / SLOPE_POINTS;
			sum -= BoattailBasePressure.expansionCp(mach, Math.atan(slope * relative)) * relative;
		}
		return sum / SLOPE_POINTS;
	}

	private static int cell(double[] x, double v) {
		int i = 0;
		while (i < x.length - 2 && v >= x[i + 1]) {
			i++;
		}
		return i;
	}
}
