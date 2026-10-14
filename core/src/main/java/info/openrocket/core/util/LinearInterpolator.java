package info.openrocket.core.util;

import java.util.Arrays;
import java.util.Iterator;
import java.util.List;
import java.util.Map;
import java.util.SortedMap;
import java.util.TreeMap;

public class LinearInterpolator implements Cloneable {

	private TreeMap<Double, Double> sortMap = new TreeMap<>();

	/** {@link #sortMap} as sorted arrays for lookups; null until built, reset by every change. */
	private volatile Table table;

	/**
	 * Construct a <code>LinearInterpolator</code> with no points. Some points must
	 * be
	 * added using {@link #addPoints(double[], double[])} before using the
	 * interpolator.
	 */
	public LinearInterpolator() {
	}

	/**
	 * Construct a <code>LinearInterpolator</code> with the given points.
	 *
	 * @param x the x-coordinates of the points.
	 * @param y the y-coordinates of the points.
	 * @throws IllegalArgumentException if the lengths of <code>x</code> and
	 *                                  <code>y</code>
	 *                                  are not equal.
	 * @see #addPoints(double[], double[])
	 */
	public LinearInterpolator(double[] x, double[] y) {
		addPoints(x, y);
	}

	public LinearInterpolator(final List<Double> x, final List<Double> y) {
		addPoints(x, y);
	}

	/**
	 * Add the point to the linear interpolation.
	 *
	 * @param x the x-coordinate of the point.
	 * @param y the y-coordinate of the point.
	 */
	public void addPoint(double x, double y) {
		sortMap.put(x, y);
		table = null;
	}

	/**
	 * Add the points to the linear interpolation.
	 *
	 * @param x the x-coordinates of the points.
	 * @param y the y-coordinates of the points.
	 * @throws IllegalArgumentException if the lengths of <code>x</code> and
	 *                                  <code>y</code>
	 *                                  are not equal.
	 */
	public void addPoints(double[] x, double[] y) {
		if (x.length != y.length) {
			throw new IllegalArgumentException("Array lengths do not match, x=" + x.length +
					" y=" + y.length);
		}
		for (int i = 0; i < x.length; i++) {
			sortMap.put(x[i], y[i]);
		}
		table = null;
	}

	public void addPoints(final List<Double> x, final List<Double> y) {
		if (x.size() != y.size()) {
			throw new IllegalArgumentException("Array lengths do not match, x=" + x.size() +
					" y=" + y.size());
		}
		for (int i = 0; i < x.size(); i++) {
			sortMap.put((Double) x.toArray()[i], (Double) y.toArray()[i]);
		}
		table = null;
	}

	/**
	 * Interpolated value at x: the value of the key x itself, else linear between the
	 * neighbouring keys, else the value of the nearest end key.
	 * <p>
	 * This works on the sorted key/value arrays, but returns exactly what the former lookups
	 * on the TreeMap returned, including its ordering of -0.0 before 0.0 and of NaN after
	 * every number, and the same arithmetic.
	 */
	public double getValue(double x) {
		Table t = table;
		if (t == null) {
			t = buildTable();
		}
		if (t.ys == null) {
			// A null y value was added through addPoints(List, List)
			return getValueFromMap(x);
		}
		final double[] xs = t.xs;
		final double[] ys = t.ys;

		// Arrays.binarySearch orders and matches doubles as Double.compare does, the order of
		// the TreeMap<Double, Double> keys
		int idx = Arrays.binarySearch(xs, x);
		if (idx >= 0) {
			// x is a key
			return ys[idx];
		}

		if (xs.length == 0) {
			throw new IllegalStateException("No points added yet to the interpolator.");
		}

		// x is smaller than the first entry
		if (x < xs[0]) {
			return ys[0];
		}

		// Keys before the insertion point compare less than x, the others greater
		int ins = -idx - 1;
		if (ins == 0) {
			// x compares below the first key without being numerically smaller (x = -0.0
			// with first key 0.0, or a NaN first key), which TreeMap.subMap(firstKey, x)
			// rejected
			throw new IllegalArgumentException("fromKey > toKey");
		}
		double x1 = xs[ins - 1];
		double y1 = ys[ins - 1];

		// Check if x is bigger than all the entries.
		if (ins == xs.length) {
			return y1;
		}
		double x2 = xs[ins];
		double y2 = ys[ins];

		return (x - x1) / (x2 - x1) * (y2 - y1) + y1;
	}

	/**
	 * Build the lookup arrays from the map. Interpolators are read concurrently (the
	 * pressure-drag curves are shared between simulations), so the arrays are published
	 * together in one immutable object.
	 */
	private Table buildTable() {
		int n = sortMap.size();
		double[] xs = new double[n];
		double[] ys = new double[n];
		int i = 0;
		for (Map.Entry<Double, Double> e : sortMap.entrySet()) {
			xs[i] = e.getKey();
			Double y = e.getValue();
			if (y == null) {
				ys = null;
				break;
			}
			ys[i] = y;
			i++;
		}
		Table t = new Table(xs, ys);
		table = t;
		return t;
	}

	/** The original lookup on the map, for the case the arrays cannot hold (null y values). */
	private double getValueFromMap(double x) {
		double x1, x2;
		Double y1, y2;

		y1 = sortMap.get(x);

		if (y1 != null) {
			// Wow, x was a key in the map. Such luck.
			return y1;
		}

		// we now know that x is not in the map, so we need to find the lower and higher
		// keys.

		// let's just make certain that our map is not empty.
		if (sortMap.isEmpty()) {
			throw new IllegalStateException("No points added yet to the interpolator.");
		}

		// firstKey in the map - cannot be null since the map is not empty.
		Double firstKey = sortMap.firstKey();

		// x is smaller than the first entry in the map.
		if (x < firstKey) {
			y1 = sortMap.get(firstKey);
			return y1;
		}

		// floor key is the largest key smaller than x - since we have at least one key,
		// and x>=firstKey, we know that floorKey != null.
		Double floorKey = sortMap.subMap(firstKey, x).lastKey();

		x1 = floorKey;
		y1 = sortMap.get(floorKey);

		// Now we need to find the key that is greater or equal to x
		SortedMap<Double, Double> tailMap = sortMap.tailMap(x);

		// Check if x is bigger than all the entries.
		if (tailMap.isEmpty()) {
			return y1;
		}
		Double ceilKey = tailMap.firstKey();

		// Check if x is bigger than all the entries.
		if (ceilKey == null) {
			return y1;
		}

		x2 = ceilKey;
		y2 = sortMap.get(ceilKey);

		return (x - x1) / (x2 - x1) * (y2 - y1) + y1;
	}

	public double[] getXPoints() {
		double[] x = new double[sortMap.size()];
		Iterator<Double> iter = sortMap.keySet().iterator();
		for (int i = 0; iter.hasNext(); i++) {
			x[i] = iter.next();
		}
		return x;
	}

	@SuppressWarnings("unchecked")
	@Override
	public LinearInterpolator clone() {
		try {
			LinearInterpolator other = (LinearInterpolator) super.clone();
			other.sortMap = (TreeMap<Double, Double>) this.sortMap.clone();
			// The table is immutable, so the clone shares it until either one changes
			other.table = this.table;
			return other;
		} catch (CloneNotSupportedException e) {
			throw new BugException("CloneNotSupportedException?!", e);
		}
	}

	/** Sorted keys and their values; ys is null if a value is null. */
	private static final class Table {
		final double[] xs;
		final double[] ys;

		Table(double[] xs, double[] ys) {
			this.xs = xs;
			this.ys = ys;
		}
	}

}
