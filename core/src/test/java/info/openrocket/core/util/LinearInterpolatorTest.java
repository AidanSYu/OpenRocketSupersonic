package info.openrocket.core.util;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

public class LinearInterpolatorTest {

	@Test
	public void oldMainTest() {
		LinearInterpolator interpolator = new LinearInterpolator(
				new double[] { 1, 1.5, 2, 4, 5 },
				new double[] { 0, 1, 0, 2, 2 });

		double[] answer = new double[] {
				/* x=0 */ 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00,
				/* x=1 */ 0.00, 0.20, 0.40, 0.60, 0.80, 1.00, 0.80, 0.60, 0.40, 0.20,
				/* x=2 */ 0.00, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90,
				/* x=3 */ 1.00, 1.10, 1.20, 1.30, 1.40, 1.50, 1.60, 1.70, 1.80, 1.90,
				/* x=4 */ 2.00, 2.00, 2.00, 2.00, 2.00, 2.00, 2.00, 2.00, 2.00, 2.00,
				/* x=5 */ 2.00, 2.00, 2.00, 2.00, 2.00, 2.00, 2.00, 2.00, 2.00, 2.00,
				/* x=6 */ 2.00
		};

		double x = 0;
		for (double v : answer) {
			assertEquals(v, interpolator.getValue(x), 0.01, "Answer wrong for x = " + x);
			x += 0.1;
		}

	}

	/**
	 * The array lookup must return bit for bit what the former TreeMap lookup returned,
	 * including at the keys, outside the range, for -0.0 / 0.0 and NaN, and after more points
	 * are added and on clones.
	 */
	@Test
	public void matchesTreeMapLookupBitForBit() {
		java.util.SplittableRandom r = new java.util.SplittableRandom(42);
		for (int trial = 0; trial < 300; trial++) {
			LinearInterpolator li = new LinearInterpolator();
			java.util.TreeMap<Double, Double> ref = new java.util.TreeMap<>();
			int n = 1 + r.nextInt(12);
			for (int i = 0; i < n; i++) {
				double x = special(r);
				double y = r.nextDouble(-5, 5);
				li.addPoint(x, y);
				ref.put(x, y);
			}
			for (int k = 0; k < 200; k++) {
				double x = k % 3 == 0 ? special(r) : r.nextDouble(-3, 3);
				if (k == 100) {
					// later additions and clones must be seen too
					double ax = special(r);
					li.addPoint(ax, 0.25);
					ref.put(ax, 0.25);
					li = li.clone();
				}
				assertSame(referenceValue(ref, x), li, x);
			}
			for (Double key : ref.keySet()) {
				assertSame(referenceValue(ref, key), li, key);
			}
		}
	}

	private static double special(java.util.SplittableRandom r) {
		switch (r.nextInt(8)) {
			case 0:
				return 0.0;
			case 1:
				return -0.0;
			case 2:
				return r.nextInt(5) - 2;
			case 3:
				return r.nextInt(4) == 0 ? Double.NaN : Double.POSITIVE_INFINITY;
			default:
				return r.nextDouble(-2, 2);
		}
	}

	private static void assertSame(Object expected, LinearInterpolator li, double x) {
		Object actual;
		try {
			actual = Double.doubleToRawLongBits(li.getValue(x));
		} catch (RuntimeException e) {
			actual = e.getClass();
		}
		assertEquals(expected, actual, "x = " + x);
	}

	/** The former LinearInterpolator.getValue on its TreeMap: raw bits of the result, or the exception class. */
	private static Object referenceValue(java.util.TreeMap<Double, Double> map, double x) {
		try {
			Double y1 = map.get(x);
			if (y1 != null) {
				return Double.doubleToRawLongBits(y1);
			}
			if (map.isEmpty()) {
				throw new IllegalStateException();
			}
			Double firstKey = map.firstKey();
			if (x < firstKey) {
				return Double.doubleToRawLongBits(map.get(firstKey));
			}
			Double floorKey = map.subMap(firstKey, x).lastKey();
			double x1 = floorKey;
			y1 = map.get(floorKey);
			java.util.SortedMap<Double, Double> tail = map.tailMap(x);
			if (tail.isEmpty()) {
				return Double.doubleToRawLongBits(y1);
			}
			Double ceilKey = tail.firstKey();
			double x2 = ceilKey;
			Double y2 = map.get(ceilKey);
			return Double.doubleToRawLongBits((x - x1) / (x2 - x1) * (y2 - y1) + y1);
		} catch (RuntimeException e) {
			return e.getClass();
		}
	}
}
