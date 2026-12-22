package info.openrocket.core.aerodynamics.barrowman;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;

import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.util.MathUtil;

/**
 * Pressure drag of nose cones at zero incidence from M 0.8 to 10, from Euler solutions.
 * <p>
 * The table holds the drag coefficient on the base area of 20 profiles (cone, secant and tangent ogive,
 * Haack, power, parabolic and ellipsoid) at 10 fineness ratios from 0.5 to 10 and 20 Mach numbers, computed
 * by the finite-volume solver in scripts/numerical-wind-tunnel, with a cylinder behind the nose. The solver
 * is within 0.5 % (mean) of Taylor-Maccoll on 17 cones from M 1.3 to 8; attached cones are stored as
 * Taylor-Maccoll. It replaces the NASA TR-R-100 tables extrapolated in fineness, the second-order
 * shock-expansion march and Modified Newtonian theory, and the blends between them.
 * <p>
 * Interpolation: linear in Mach number, logarithmic in the shape parameter (a parameter of 0 is a cone for ogives and
 * parabolas and a flat face for power shapes; 1 is a cone for power shapes), log-log in fineness, extended
 * beyond fineness 10 at the last slope; below 0.5 linear to the flat face at 0.
 */
final class NoseWaveDragTable {

	static final double MIN_MACH = 0.8;
	static final double MAX_MACH = 10.0;

	private static final String RESOURCE = "nose-wave-drag.csv";

	/** Profile of one shape parameter: ln C_D [fineness][Mach]; null for a flat face. */
	private static final class Entry {
		final double param;
		final double[][] lnCd;

		Entry(double param, double[][] lnCd) {
			this.param = param;
			this.lnCd = lnCd;
		}
	}

	private static final double[] MACH;
	private static final double[] LN_FINENESS;
	private static final Map<Transition.Shape, List<Entry>> FAMILIES = new EnumMap<>(Transition.Shape.class);

	static {
		double[] mach = null;
		List<Double> fineness = new ArrayList<>();
		Map<String, List<double[]>> rows = new java.util.LinkedHashMap<>();
		try (InputStream in = NoseWaveDragTable.class.getResourceAsStream(RESOURCE)) {
			if (in == null) {
				throw new IllegalStateException("Missing resource " + RESOURCE);
			}
			BufferedReader reader = new BufferedReader(new InputStreamReader(in, StandardCharsets.US_ASCII));
			for (String line = reader.readLine(); line != null; line = reader.readLine()) {
				if (line.isEmpty() || line.charAt(0) == '#') {
					continue;
				}
				String[] s = line.split(",");
				double[] v = new double[s.length - 3];
				boolean header = s[0].equals("mach");
				for (int i = 0; i < v.length; i++) {
					double x = Double.parseDouble(s[i + 3]);
					v[i] = header ? x : Math.log(x);
				}
				if (header) {
					mach = v;
					continue;
				}
				double f = Math.log(Double.parseDouble(s[2]));
				if (!fineness.contains(f)) {
					fineness.add(f);
				}
				rows.computeIfAbsent(s[0] + "," + s[1], k -> new ArrayList<>()).add(v);
			}
		} catch (IOException e) {
			throw new IllegalStateException("Cannot read " + RESOURCE, e);
		}
		MACH = mach;
		LN_FINENESS = fineness.stream().mapToDouble(Double::doubleValue).toArray();
		Entry cone = null;
		for (Map.Entry<String, List<double[]>> r : rows.entrySet()) {
			String[] key = r.getKey().split(",");
			Entry e = new Entry(Double.parseDouble(key[1]), r.getValue().toArray(new double[0][]));
			if (key[0].equals("cone")) {
				cone = e;
				FAMILIES.put(Transition.Shape.CONICAL, List.of(e));
				continue;
			}
			Transition.Shape shape = Transition.Shape.valueOf(key[0].toUpperCase(java.util.Locale.ROOT));
			List<Entry> family = FAMILIES.get(shape);
			if (family == null) {
				family = new ArrayList<>();
				FAMILIES.put(shape, family);
				if (shape == Transition.Shape.POWER) {
					family.add(new Entry(0, null));
				} else if (shape == Transition.Shape.OGIVE || shape == Transition.Shape.PARABOLIC) {
					family.add(new Entry(0, cone.lnCd));
				}
			}
			family.add(e);
		}
		FAMILIES.get(Transition.Shape.POWER).add(new Entry(1, cone.lnCd));
	}

	private NoseWaveDragTable() {
	}

	/** Mach numbers of the table. */
	static double[] machs() {
		return MACH.clone();
	}

	/**
	 * Pressure drag coefficient on the base area.
	 *
	 * @param shape    nose shape
	 * @param param    OpenRocket's shape parameter
	 * @param fineness length / base diameter
	 * @param mach     Mach number, held at the ends of the table's range
	 */
	static double dragCoefficient(Transition.Shape shape, double param, double fineness, double mach) {
		List<Entry> family = FAMILIES.get(shape);
		int n = family.size();
		if (n == 1) {
			return value(family.get(0), fineness, mach);
		}
		int i = 0;
		while (i < n - 2 && param >= family.get(i + 1).param) {
			i++;
		}
		Entry a = family.get(i);
		Entry b = family.get(i + 1);
		double w = MathUtil.clamp((param - a.param) / (b.param - a.param), 0, 1);
		return Math.exp((1 - w) * Math.log(value(a, fineness, mach)) + w * Math.log(value(b, fineness, mach)));
	}

	private static double value(Entry e, double fineness, double mach) {
		if (e.lnCd == null) {
			return flatFace(mach);
		}
		double m = MathUtil.clamp(mach, MACH[0], MACH[MACH.length - 1]);
		int j = 0;
		while (j < MACH.length - 2 && m >= MACH[j + 1]) {
			j++;
		}
		double w = (m - MACH[j]) / (MACH[j + 1] - MACH[j]);
		return (1 - w) * atMach(e, fineness, j) + w * atMach(e, fineness, j + 1);
	}

	private static double atMach(Entry e, double fineness, int j) {
		double min = Math.exp(LN_FINENESS[0]);
		if (fineness < min) {
			double t = Math.max(fineness, 0) / min;
			return (1 - t) * flatFace(MACH[j]) + t * Math.exp(e.lnCd[0][j]);
		}
		double x = Math.log(fineness);
		int i = 0;
		while (i < LN_FINENESS.length - 2 && x >= LN_FINENESS[i + 1]) {
			i++;
		}
		double w = (x - LN_FINENESS[i]) / (LN_FINENESS[i + 1] - LN_FINENESS[i]);
		return Math.exp((1 - w) * e.lnCd[i][j] + w * e.lnCd[i + 1][j]);
	}

	/** Drag coefficient of a flat face normal to the stream. */
	private static double flatFace(double mach) {
		return BarrowmanCalculator.calculateStagnationCD(mach);
	}
}
