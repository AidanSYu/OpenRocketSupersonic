package info.openrocket.core.aerodynamics;

import static info.openrocket.core.models.atmosphere.AtmosphericConditions.GAMMA;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import info.openrocket.core.aerodynamics.barrowman.SymmetricComponentCalc;
import info.openrocket.core.aerodynamics.shocks.NormalShockRelations;
import info.openrocket.core.aerodynamics.shocks.ObliqueShockSolver;
import info.openrocket.core.aerodynamics.shocks.PrandtlMeyerExpansion;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.SymmetricComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.CoordinateIF;
import info.openrocket.core.util.MathUtil;
import info.openrocket.core.util.ModID;

import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

/**
 * Pre-computed shock geometry along the rocket body for a given freestream Mach number.
 * <p>
 * At supersonic speeds, the nose generates an oblique shock that alters the local
 * flow conditions (Mach, pressure, temperature) for downstream components. Body
 * transitions (shoulders, boattails) create additional shocks or expansion fans.
 * <p>
 * This class walks the rocket body nose-to-tail, computing post-shock/expansion
 * flow conditions at each axial station. Component calculators (especially
 * {@link info.openrocket.core.aerodynamics.barrowman.FinSetCalc}) can then query
 * the local flow conditions at their axial position instead of using freestream values.
 * <p>
 * At subsonic Mach, this is a no-op passthrough — all local conditions equal freestream.
 *
 * @see info.openrocket.core.aerodynamics.barrowman.FinSetCalc
 * @see info.openrocket.core.aerodynamics.barrowman.SymmetricComponentCalc
 */
public class ShockGeometry {

	private static final Logger log = LoggerFactory.getLogger(ShockGeometry.class);

	/** Number of strips per symmetric component for surface marching */
	private static final int STRIPS_PER_COMPONENT = 20;

	/** Minimum angle change to trigger shock/expansion computation (radians) */
	private static final double MIN_TURN_ANGLE = 1e-6;

	/**
	 * Lowest static temperature, as a fraction of freestream, to which a Prandtl-Meyer
	 * expansion is followed (see {@link #turn}): about 20-30 K, the condensation point of
	 * nitrogen, below which the perfect-gas expansion no longer describes air.
	 */
	private static final double MIN_EXPANSION_TEMPERATURE_RATIO = 0.1;

	/** Upper Mach limit for smooth shock geometry activation blending.
	 *  Below M=1.0: no shock geometry. Above this: full corrections.
	 *  Between M=1.0 and this value: corrections are linearly blended toward freestream. */
	private static final double SHOCK_BLEND_MACH = 1.1;

	/**
	 * Bounds of the pressure-recovery length downstream of a corner onto a cylinder,
	 * in body diameters (see {@link #recoveryLength}).
	 */
	private static final double MIN_RECOVERY_CALIBERS = 0.25;
	private static final double MAX_RECOVERY_CALIBERS = 2.0;

	/** Body diameters downstream of a corner sampled at quarter-diameter spacing. */
	private static final double RECOVERY_SAMPLE_CALIBERS = 8.0;

	/**
	 * Local flow conditions at a point along the rocket body.
	 */
	public static class LocalConditions {
		/** Axial position from rocket nose (meters) */
		public final double x;
		/** Local Mach number behind shock/expansion */
		public final double localMach;
		/** Static pressure ratio: p_local / p_freestream */
		public final double pressureRatio;
		/** Static temperature ratio: T_local / T_freestream */
		public final double temperatureRatio;
		/** Dynamic pressure ratio: q_local / q_freestream */
		public final double dynamicPressureRatio;

		public LocalConditions(double x, double localMach, double pressureRatio,
				double temperatureRatio, double dynamicPressureRatio) {
			this.x = x;
			this.localMach = localMach;
			this.pressureRatio = pressureRatio;
			this.temperatureRatio = temperatureRatio;
			this.dynamicPressureRatio = dynamicPressureRatio;
		}
	}

	/** Freestream (subsonic) passthrough conditions */
	private static final ShockGeometry SUBSONIC = new ShockGeometry();

	private final double freestreamMach;
	private final boolean isSupersonic;

	/**
	 * Sorted list of local conditions along the body (nose to tail), or null when the
	 * stations are interpolated on demand between two cached Mach nodes ({@link #lo},
	 * {@link #hi}).
	 */
	private final List<LocalConditions> stations;

	/*
	 * On-demand interpolation of a Cache result: station i is lo[i] and hi[i] interpolated
	 * at t, then blended toward freestream when blending. The arithmetic is exactly that of
	 * the former eager loop, so every station has the same value whether it is evaluated
	 * on demand or all at once; the aerodynamic calculators read only a few stations per
	 * evaluation.
	 */
	private final List<LocalConditions> lo;
	private final List<LocalConditions> hi;
	/*
	 * Station x and local Mach as arrays, for the readers that sample many positions per
	 * evaluation (getSurfaceMachAt): x and Mach of the stations (or of the lower node), and the
	 * Mach of the upper node (null when the stations are not interpolated). The values are the
	 * fields of the same LocalConditions, so they read exactly the same numbers.
	 */
	private final double[] xs;
	private final double[] loMach;
	private final double[] hiMach;
	/** Whether xs is non-decreasing (always so for the body march; checked, not assumed). */
	private final boolean sortedStations;
	/**
	 * Station interval of the last getSurfaceMachAt, where the next search starts. It affects
	 * only the amount of work, never the result (see intervalNear), so a stale or racy value is
	 * harmless.
	 */
	private int searchHint = -1;
	private final double t;
	private final boolean blending;
	private final double blend;

	/** Aft end of the active body (m from the nose), NaN when not known. */
	private final double bodyAftX;

	/** Private constructor for subsonic passthrough */
	private ShockGeometry() {
		this.freestreamMach = 0;
		this.isSupersonic = false;
		this.stations = Collections.emptyList();
		this.bodyAftX = Double.NaN;
		this.lo = null;
		this.hi = null;
		this.xs = new double[0];
		this.loMach = new double[0];
		this.hiMach = null;
		this.sortedStations = true;
		this.t = 0;
		this.blending = false;
		this.blend = 0;
	}

	private ShockGeometry(double freestreamMach, List<LocalConditions> stations, double bodyAftX) {
		this.freestreamMach = freestreamMach;
		this.isSupersonic = true;
		this.stations = stations;
		this.bodyAftX = bodyAftX;
		this.lo = null;
		this.hi = null;
		this.xs = stationXs(stations);
		this.loMach = stationMachs(stations);
		this.hiMach = null;
		this.sortedStations = isSorted(xs);
		this.t = 0;
		this.blending = false;
		this.blend = 0;
	}

	/** Stations interpolated on demand between the same-layout nodes lo and hi. */
	private ShockGeometry(double freestreamMach, Node lo, Node hi, double t, double bodyAftX) {
		this.freestreamMach = freestreamMach;
		this.isSupersonic = true;
		this.stations = null;
		this.bodyAftX = bodyAftX;
		this.lo = lo.stations;
		this.hi = hi.stations;
		this.xs = lo.x;
		this.loMach = lo.mach;
		this.hiMach = hi.mach;
		this.sortedStations = lo.sorted;
		this.t = t;
		if (freestreamMach < SHOCK_BLEND_MACH) {
			double b = (freestreamMach - 1.0) / (SHOCK_BLEND_MACH - 1.0);
			this.blend = Math.max(0, Math.min(1, b));
			this.blending = true;
		} else {
			this.blend = 0;
			this.blending = false;
		}
	}

	/**
	 * Compute the shock geometry for the given flight configuration and conditions.
	 * <p>
	 * At subsonic speeds (M &lt; 1.0), returns a no-op passthrough.
	 * At supersonic speeds, walks the body nose-to-tail computing local flow
	 * conditions behind shocks and expansion fans.
	 * <p>
	 * This is the exact, uncached computation. Aerodynamic calculators evaluated
	 * many times per flight should go through a {@link Cache} instead.
	 *
	 * @param configuration the current flight configuration
	 * @param conditions    the current flight conditions
	 * @return the shock geometry, or a subsonic passthrough
	 */
	public static ShockGeometry compute(FlightConfiguration configuration,
			FlightConditions conditions) {
		// Model-ablation hook; production default is false (see AblationConfig).
		if (AblationConfig.disableShockGeometry) {
			return SUBSONIC;
		}
		double mach = conditions.getMach();
		if (mach <= 1.0) {
			return SUBSONIC;
		}

		List<SymmetricComponent> bodyChain = buildBodyChain(configuration);
		if (bodyChain.isEmpty()) {
			return SUBSONIC;
		}

		List<LocalConditions> stations = computeStations(mach, bodyChain);
		return blendNearSonic(mach, stations, computeBodyAftX(configuration));
	}

	/**
	 * Smooth activation: blend corrections toward freestream near M=1.0
	 * to eliminate the step discontinuity when shock geometry first activates.
	 */
	private static ShockGeometry blendNearSonic(double mach, List<LocalConditions> stations,
			double bodyAftX) {
		if (mach < SHOCK_BLEND_MACH) {
			double blend = (mach - 1.0) / (SHOCK_BLEND_MACH - 1.0);
			blend = Math.max(0, Math.min(1, blend));
			for (int i = 0; i < stations.size(); i++) {
				LocalConditions s = stations.get(i);
				double bMach = mach + blend * (s.localMach - mach);
				double bP = 1.0 + blend * (s.pressureRatio - 1.0);
				double bT = 1.0 + blend * (s.temperatureRatio - 1.0);
				double bQ = 1.0 + blend * (s.dynamicPressureRatio - 1.0);
				stations.set(i, new LocalConditions(s.x, bMach, bP, bT, bQ));
			}
		}
		return new ShockGeometry(mach, stations, bodyAftX);
	}

	/**
	 * Per-calculator cache of shock geometries.
	 * <p>
	 * The geometry depends only on the active body chain and the freestream Mach
	 * number, but is requested for every aerodynamic evaluation (four times per RK4
	 * step). The cache solves the exact geometry on a fixed Mach grid of spacing
	 * {@link #MACH_STEP} and linearly interpolates the station values between the two
	 * enclosing nodes, so the result stays continuous in Mach (no staircase) while a
	 * flight solves each grid node only once. The interpolation error is second order
	 * in the grid spacing, far below the accuracy of the underlying flow model.
	 * <p>
	 * Instances are not thread-safe; each aerodynamic calculator instance (one per
	 * simulation) owns its own cache. The owner must call {@link #clear()} when the
	 * rocket geometry changes.
	 */
	public static final class Cache {
		/** Mach grid spacing of the cached nodes. */
		static final double MACH_STEP = 0.002;
		/** Maximum number of cached Mach nodes (least recently used are evicted). */
		private static final int MAX_NODES = 512;

		private List<SymmetricComponent> chainKey = null;

		/*
		 * Body chain and aft end of the configuration they were built for. Both walk the
		 * component tree (the aft end through toAbsolute of every active component), and both
		 * depend only on the tree, the component geometry and the active stages, so they are
		 * rebuilt only when the configuration, its modID, the rocket's modID or the active
		 * stage mask changes (as for the sanitizer geometry of BarrowmanCalculator).
		 */
		private FlightConfiguration bodyConfig = null;
		private ModID bodyConfigModID = null;
		private ModID bodyRocketModID = null;
		private long bodyStageMask = 0;
		private List<SymmetricComponent> bodyChain = null;
		/** Fore-end x of each chain component (computeStations' toAbsolute), built with the first node. */
		private ChainPositions chainPositions = null;
		private boolean bodyAftXValid = false;
		private double bodyAftX = Double.NaN;

		private final Map<Long, Node> nodes =
				new LinkedHashMap<>(64, 0.75f, true) {
					@Override
					protected boolean removeEldestEntry(Map.Entry<Long, Node> eldest) {
						return size() > MAX_NODES;
					}
				};

		/**
		 * Shock geometry for the given configuration and conditions, equal to
		 * {@link ShockGeometry#compute} up to the grid interpolation.
		 */
		public ShockGeometry get(FlightConfiguration configuration, FlightConditions conditions) {
			if (AblationConfig.disableShockGeometry) {
				return SUBSONIC;
			}
			double mach = conditions.getMach();
			if (mach <= 1.0) {
				return SUBSONIC;
			}
			List<SymmetricComponent> bodyChain = bodyChain(configuration);
			if (bodyChain.isEmpty()) {
				return SUBSONIC;
			}
			if (bodyChain != chainKey && !sameComponents(bodyChain, chainKey)) {
				// Staging or a different configuration changes the body chain
				nodes.clear();
				chainKey = bodyChain;
			}

			long index = (long) Math.floor((mach - 1.0) / MACH_STEP);
			double machLo = 1.0 + index * MACH_STEP;
			double t = (mach - machLo) / MACH_STEP;
			Node lo = node(index, bodyChain);
			Node hi = node(index + 1, bodyChain);

			if (!bodyAftXValid) {
				bodyAftX = computeBodyAftX(configuration);
				bodyAftXValid = true;
			}
			if (sameLayout(lo.x, hi.x)) {
				// Stations are interpolated (and blended near M 1) when read; see station(int)
				return new ShockGeometry(mach, lo, hi, t, bodyAftX);
			}
			// The station layout is fixed by the geometry, so this is only a safety net.
			return blendNearSonic(mach, computeStations(mach, bodyChain), bodyAftX);
		}

		/** Forget all cached nodes (call when the rocket geometry changes). */
		public void clear() {
			nodes.clear();
			chainKey = null;
			bodyConfig = null;
			bodyChain = null;
			chainPositions = null;
			bodyAftXValid = false;
		}

		/**
		 * The body chain of the configuration, rebuilt when the configuration or its active
		 * stages changed since the last call (which also invalidates the aft end).
		 */
		private List<SymmetricComponent> bodyChain(FlightConfiguration configuration) {
			long stageMask = 0;
			int stages = configuration.getRocket().getStageCount();
			for (int i = 0; i < stages; i++) {
				if (configuration.isStageActive(i)) {
					stageMask |= 1L << (i & 63);
				}
			}
			ModID configModID = configuration.getModID();
			ModID rocketModID = configuration.getRocket().getModID();
			if (bodyChain == null || bodyConfig != configuration || bodyConfigModID != configModID
					|| bodyRocketModID != rocketModID || bodyStageMask != stageMask) {
				bodyChain = buildBodyChain(configuration);
				bodyConfig = configuration;
				bodyConfigModID = configModID;
				bodyRocketModID = rocketModID;
				bodyStageMask = stageMask;
				chainPositions = null;
				bodyAftXValid = false;
			}
			return bodyChain;
		}

		private Node node(long index, List<SymmetricComponent> bodyChain) {
			Node node = nodes.get(index);
			if (node == null) {
				// Node 0 sits exactly on M = 1, where no shock can form; evaluate it just above.
				double nodeMach = Math.max(1.0 + index * MACH_STEP, 1.0 + 1e-6);
				if (chainPositions == null || chainPositions.chain != bodyChain) {
					chainPositions = new ChainPositions(bodyChain);
				}
				node = new Node(Collections.unmodifiableList(computeStations(nodeMach, bodyChain, chainPositions)));
				nodes.put(index, node);
			}
			return node;
		}

		private static boolean sameLayout(double[] a, double[] b) {
			if (a.length != b.length) {
				return false;
			}
			for (int i = 0; i < a.length; i++) {
				if (a[i] != b[i]) {
					return false;
				}
			}
			return true;
		}

		private static boolean sameComponents(List<SymmetricComponent> a, List<SymmetricComponent> b) {
			if (b == null || a.size() != b.size()) {
				return false;
			}
			for (int i = 0; i < a.size(); i++) {
				if (a.get(i) != b.get(i)) {
					return false;
				}
			}
			return true;
		}
	}

	/**
	 * Get the local flow conditions at the given axial position.
	 * <p>
	 * For subsonic flight, returns freestream conditions (all ratios = 1).
	 * For supersonic flight, interpolates between computed stations.
	 *
	 * @param x axial position from rocket nose (meters)
	 * @return local flow conditions at that position
	 */
	public LocalConditions getConditionsAt(double x) {
		int n = getStationCount();
		if (!isSupersonic || n == 0) {
			return new LocalConditions(x, freestreamMach > 0 ? freestreamMach : 0.3,
					1.0, 1.0, 1.0);
		}

		// Before first station: use first station values
		if (x <= stationX(0)) {
			LocalConditions first = station(0);
			return new LocalConditions(x, first.localMach, first.pressureRatio,
					first.temperatureRatio, first.dynamicPressureRatio);
		}

		// After last station: use last station values
		if (x >= stationX(n - 1)) {
			LocalConditions last = station(n - 1);
			return new LocalConditions(x, last.localMach, last.pressureRatio,
					last.temperatureRatio, last.dynamicPressureRatio);
		}

		// Binary search for the enclosing interval (stations sorted by x)
		int lo = 0, hi = n - 1;
		while (hi - lo > 1) {
			int mid = (lo + hi) >>> 1;
			if (stationX(mid) <= x) {
				lo = mid;
			} else {
				hi = mid;
			}
		}

		LocalConditions s1 = station(lo);
		LocalConditions s2 = station(hi);
		double dx = s2.x - s1.x;

		// Guard against division by zero when two stations share the same x
		if (dx < 1e-12) {
			return new LocalConditions(x, s1.localMach, s1.pressureRatio,
					s1.temperatureRatio, s1.dynamicPressureRatio);
		}

		double t = (x - s1.x) / dx;
		return new LocalConditions(x,
				s1.localMach + t * (s2.localMach - s1.localMach),
				s1.pressureRatio + t * (s2.pressureRatio - s1.pressureRatio),
				s1.temperatureRatio + t * (s2.temperatureRatio - s1.temperatureRatio),
				s1.dynamicPressureRatio + t * (s2.dynamicPressureRatio - s1.dynamicPressureRatio));
	}

	/**
	 * Local Mach number of the body-surface flow at the given axial position, interpolated as
	 * in {@link #getConditionsAt}, or NaN ahead of the first station (upstream of the body,
	 * where the stream has not been disturbed by it) and for the subsonic passthrough.
	 * It allocates nothing, for callers that sample many positions per evaluation.
	 *
	 * @param x axial position from rocket nose (meters)
	 * @return local surface Mach number, or NaN
	 */
	public double getSurfaceMachAt(double x) {
		int n = getStationCount();
		if (!isSupersonic || n == 0 || x < stationX(0)) {
			return Double.NaN;
		}
		if (x >= stationX(n - 1)) {
			return stationMach(n - 1);
		}
		int lo = sortedStations && !Double.isNaN(x) ? intervalNear(x, n) : bisect(x, 0, n - 1);
		int hi = lo + 1;
		double x1 = stationX(lo);
		double dx = stationX(hi) - x1;
		double m1 = stationMach(lo);
		if (dx < 1e-12) {
			return m1;
		}
		return m1 + (x - x1) / dx * (stationMach(hi) - m1);
	}

	/**
	 * Exact integral over [a, b] of the surface Mach number minus a reference Mach number. The
	 * surface Mach number is that of {@link #getSurfaceMachAt}, linear between stations and
	 * constant behind the last one; ahead of the first station (the stream the body has not
	 * reached) the integrand is zero. Two stations at the same x (a shock or a corner
	 * expansion) are a jump of the integrand, which the integral passes through continuously, so
	 * an average taken this way changes continuously as the interval slides across the jump.
	 *
	 * @param a       lower end (m from the nose)
	 * @param b       upper end, at least a
	 * @param refMach reference Mach number subtracted from the surface Mach number
	 * @return integral of (M_surface - refMach) dx over [a, b], 0 for the subsonic passthrough
	 */
	public double surfaceMachPerturbationIntegral(double a, double b, double refMach) {
		int n = getStationCount();
		if (!isSupersonic || n == 0 || !(b > a)) {
			return 0;
		}
		double sum = 0;
		double x0 = stationX(0);
		double xn = stationX(n - 1);
		if (b > xn) {
			double lo = Math.max(a, xn);
			sum += (b - lo) * (stationMach(n - 1) - refMach);
		}
		double from = Math.max(a, x0);
		double to = Math.min(b, xn);
		if (to > from) {
			int i = sortedStations ? bisect(from, 0, n - 1) : 0;
			for (; i < n - 1 && (!sortedStations || stationX(i) < to); i++) {
				double xa = stationX(i);
				double xb = stationX(i + 1);
				double lo = Math.max(xa, from);
				double hi = Math.min(xb, to);
				if (!(hi > lo)) {
					continue;
				}
				double ma = stationMach(i);
				double slope = (stationMach(i + 1) - ma) / (xb - xa);
				double mid = 0.5 * (lo + hi);
				sum += (hi - lo) * (ma + slope * (mid - xa) - refMach);
			}
		}
		return sum;
	}

	/**
	 * The interval of {@link #bisect} for stations sorted by x, found by walking from the
	 * interval of the previous call: a caller samples positions close together (the chord
	 * points of a fin), a few stations apart. On sorted stations the interval with
	 * xs[lo] &lt;= x &lt; xs[lo + 1] is unique, so it is the one bisect finds, wherever the search
	 * starts; the hint only saves work.
	 *
	 * @param x position, with xs[0] &lt;= x &lt; xs[n - 1]
	 * @param n number of stations
	 * @return lo
	 */
	private int intervalNear(double x, int n) {
		int i = searchHint;
		if (i < 0 || i > n - 2) {
			i = bisect(x, 0, n - 1);
		} else if (xs[i] <= x) {
			int steps = 0;
			while (xs[i + 1] <= x) {
				i++;
				if (++steps == HINT_STEPS) {
					i = bisect(x, i, n - 1);
					break;
				}
			}
		} else {
			int steps = 0;
			while (xs[i] > x) {
				i--;
				if (++steps == HINT_STEPS && xs[i] > x) {
					i = bisect(x, 0, i);
					break;
				}
			}
		}
		searchHint = i;
		return i;
	}

	/** Stations walked from the hint of {@link #intervalNear} before bisecting the rest. */
	private static final int HINT_STEPS = 8;

	/**
	 * Bisection for the station interval enclosing x.
	 *
	 * @param x  position, with xs[lo] &lt;= x &lt; xs[hi] (or NaN)
	 * @param lo lower end of the search
	 * @param hi upper end of the search
	 * @return lo with xs[lo] &lt;= x &lt; xs[lo + 1]
	 */
	private int bisect(double x, int lo, int hi) {
		while (hi - lo > 1) {
			int mid = (lo + hi) >>> 1;
			if (xs[mid] <= x) {
				lo = mid;
			} else {
				hi = mid;
			}
		}
		return lo;
	}

	/** The local Mach number of {@link #station(int)}, by the same arithmetic. */
	private double stationMach(int i) {
		if (hiMach == null) {
			return loMach[i];
		}
		double a = loMach[i];
		double localMach = a + t * (hiMach[i] - a);
		if (!blending) {
			return localMach;
		}
		return freestreamMach + blend * (localMach - freestreamMach);
	}

	/**
	 * Aft end of the active body: the largest x at which an active symmetric component on the
	 * centerline ends, so a separated lower stage is not counted. Used for the length of body behind a fin
	 * set, on which the supersonic fin-body carry-over lift lands (NACA Report 1307).
	 *
	 * @return axial position from the nose (m), or NaN for the subsonic passthrough
	 */
	public double getBodyAftX() {
		return bodyAftX;
	}

	/**
	 * Whether two shock geometries describe the same flow, value for value: the same object,
	 * or the same freestream Mach number and aft end over the same station list, or over the
	 * same pair of cached Mach nodes at the same interpolation weight. A {@link Cache} returns
	 * a new geometry for every request; two requests at the same Mach number give geometries
	 * for which this holds.
	 *
	 * @param a a geometry, or null
	 * @param b a geometry, or null
	 * @return true if every query answers the same for both
	 */
	public static boolean sameFlow(ShockGeometry a, ShockGeometry b) {
		if (a == b) {
			return true;
		}
		if (a == null || b == null || a.isSupersonic != b.isSupersonic || !a.isSupersonic) {
			return false;
		}
		if (Double.doubleToLongBits(a.freestreamMach) != Double.doubleToLongBits(b.freestreamMach)
				|| Double.doubleToLongBits(a.bodyAftX) != Double.doubleToLongBits(b.bodyAftX)) {
			return false;
		}
		if (a.stations != null || b.stations != null) {
			return a.stations == b.stations;
		}
		return a.lo == b.lo && a.hi == b.hi && Double.doubleToLongBits(a.t) == Double.doubleToLongBits(b.t)
				&& a.blending == b.blending && Double.doubleToLongBits(a.blend) == Double.doubleToLongBits(b.blend);
	}

	/**
	 * @return true if this geometry was computed for supersonic conditions
	 */
	public boolean isSupersonic() {
		return isSupersonic;
	}

	/**
	 * Weight with which the station corrections are blended in near M 1 (see
	 * {@link #blendNearSonic}): 0 at and below M 1, 1 from {@code SHOCK_BLEND_MACH} on. The
	 * local Mach number of every station is freestream plus this weight times the unblended
	 * correction, so a caller may divide it out to apply its own transonic weighting.
	 *
	 * @param mach freestream Mach number
	 * @return blend weight in [0, 1]
	 */
	public static double nearSonicBlend(double mach) {
		return Math.max(0, Math.min(1, (mach - 1.0) / (SHOCK_BLEND_MACH - 1.0)));
	}

	/**
	 * @return the freestream Mach number used for this computation
	 */
	public double getFreestreamMach() {
		return freestreamMach;
	}

	/**
	 * @return the number of computed stations
	 */
	public int getStationCount() {
		return xs.length;
	}

	/** Axial position of station i (that of the lower node; both nodes share the layout). */
	private double stationX(int i) {
		return xs[i];
	}

	private static double[] stationXs(List<LocalConditions> stations) {
		double[] x = new double[stations.size()];
		for (int i = 0; i < x.length; i++) {
			x[i] = stations.get(i).x;
		}
		return x;
	}

	private static double[] stationMachs(List<LocalConditions> stations) {
		double[] mach = new double[stations.size()];
		for (int i = 0; i < mach.length; i++) {
			mach[i] = stations.get(i).localMach;
		}
		return mach;
	}

	private static boolean isSorted(double[] x) {
		for (int i = 1; i < x.length; i++) {
			if (!(x[i - 1] <= x[i])) {
				return false;
			}
		}
		return true;
	}

	/** A cached Mach node of {@link Cache}: its stations, and their x and Mach as arrays. */
	private static final class Node {
		final List<LocalConditions> stations;
		final double[] x;
		final double[] mach;
		final boolean sorted;

		Node(List<LocalConditions> stations) {
			this.stations = stations;
			this.x = stationXs(stations);
			this.mach = stationMachs(stations);
			this.sorted = isSorted(x);
		}
	}

	/**
	 * Station i. For an interpolated geometry this is the Mach interpolation between the
	 * two cached nodes followed by the near-sonic blend of {@link #blendNearSonic}, with
	 * the same operations in the same order.
	 */
	private LocalConditions station(int i) {
		if (stations != null) {
			return stations.get(i);
		}
		LocalConditions a = lo.get(i);
		LocalConditions b = hi.get(i);
		double mach = freestreamMach;
		double localMach = a.localMach + t * (b.localMach - a.localMach);
		double p = a.pressureRatio + t * (b.pressureRatio - a.pressureRatio);
		double temp = a.temperatureRatio + t * (b.temperatureRatio - a.temperatureRatio);
		// q ratio is relative to the freestream Mach, so rebuild it at this Mach
		double q = computeDynamicPressureRatio(localMach, mach, p);
		if (!blending) {
			return new LocalConditions(a.x, localMach, p, temp, q);
		}
		double bMach = mach + blend * (localMach - mach);
		double bP = 1.0 + blend * (p - 1.0);
		double bT = 1.0 + blend * (temp - 1.0);
		double bQ = 1.0 + blend * (q - 1.0);
		return new LocalConditions(a.x, bMach, bP, bT, bQ);
	}

	/**
	 * @return unmodifiable list of all computed stations
	 */
	public List<LocalConditions> getStations() {
		if (stations == null) {
			List<LocalConditions> all = new ArrayList<>(lo.size());
			for (int i = 0; i < lo.size(); i++) {
				all.add(station(i));
			}
			return Collections.unmodifiableList(all);
		}
		return Collections.unmodifiableList(stations);
	}

	// ---- Body chain construction ----

	private static double computeBodyAftX(FlightConfiguration configuration) {
		double aft = Double.NaN;
		for (RocketComponent comp : configuration.getActiveComponents()) {
			if (comp instanceof SymmetricComponent) {
				CoordinateIF[] abs = comp.toAbsolute(Coordinate.NUL);
				for (CoordinateIF c : abs) {
					if (Math.hypot(c.getY(), c.getZ()) > 1e-6) {
						continue; // pods and side boosters are not part of the main body
					}
					double end = c.getX() + comp.getLength();
					if (Double.isNaN(aft) || end > aft) {
						aft = end;
					}
				}
			}
		}
		return aft;
	}

	/**
	 * Build the ordered list of SymmetricComponents from nose to tail
	 * following the linked-list chain via getNextSymmetricComponent().
	 */
	private static List<SymmetricComponent> buildBodyChain(FlightConfiguration configuration) {
		List<SymmetricComponent> chain = new ArrayList<>();

		// Find the foremost SymmetricComponent (nose)
		SymmetricComponent nose = null;
		for (RocketComponent comp : configuration.getActiveComponents()) {
			if (comp instanceof SymmetricComponent) {
				SymmetricComponent sym = (SymmetricComponent) comp;
				if (sym.getPreviousSymmetricComponent() == null) {
					nose = sym;
					break;
				}
			}
		}

		if (nose == null) {
			return chain;
		}

		// Walk the chain from nose to tail
		SymmetricComponent current = nose;
		while (current != null) {
			chain.add(current);
			current = current.getNextSymmetricComponent();
		}

		return chain;
	}

	// ---- Shock/expansion computation ----

	/**
	 * Local flow state carried along the body during marching. Pressures are
	 * normalised by the freestream static pressure, temperatures by the freestream
	 * static temperature; {@code p0Ratio} is the total-pressure ratio relative to
	 * freestream accumulated across all shocks crossed so far.
	 */
	private static final class FlowState {
		final double freestreamMach;
		/** Freestream p0/p and T0/T. */
		final double p0OverPInf;
		final double t0OverTInf;
		double mach;
		double pRatio = 1.0;
		double tRatio = 1.0;
		double p0Ratio = 1.0;
		/** Expansion limit of {@link #turn} and its Prandtl-Meyer angle, set on first use. */
		private boolean expansionLimitSet = false;
		private double machLimit;
		private double nuLimit;

		FlowState(double freestreamMach) {
			this.freestreamMach = freestreamMach;
			this.mach = freestreamMach;
			this.p0OverPInf = isentropicPressureRatio(freestreamMach);
			this.t0OverTInf = 1.0 + 0.5 * (GAMMA - 1.0) * freestreamMach * freestreamMach;
		}

		/**
		 * Mach number at which the expanding stream reaches MIN_EXPANSION_TEMPERATURE_RATIO of
		 * the freestream static temperature (see {@link #turn}). It depends on the freestream
		 * only, so it and its Prandtl-Meyer angle are evaluated once per march.
		 */
		double expansionMachLimit() {
			setExpansionLimit();
			return machLimit;
		}

		/** Prandtl-Meyer angle of {@link #expansionMachLimit()}. */
		double expansionNuLimit() {
			setExpansionLimit();
			return nuLimit;
		}

		private void setExpansionLimit() {
			if (!expansionLimitSet) {
				machLimit = Math.sqrt(2.0 / (GAMMA - 1.0)
						* (t0OverTInf / MIN_EXPANSION_TEMPERATURE_RATIO - 1.0));
				nuLimit = PrandtlMeyerExpansion.nu(machLimit, GAMMA);
				expansionLimitSet = true;
			}
		}

		/** Isentropically set the static pressure, keeping p0 and T0. */
		void setStaticPressure(double p) {
			pRatio = p;
			double p0OverP = p0Ratio * p0OverPInf / p;
			double m2 = 2.0 / (GAMMA - 1.0) * (Math.pow(p0OverP, (GAMMA - 1.0) / GAMMA) - 1.0);
			mach = Math.sqrt(Math.max(m2, 0));
			tRatio = t0OverTInf / (1.0 + 0.5 * (GAMMA - 1.0) * mach * mach);
		}

		/** Isentropically set the Mach number, keeping p0 and T0. */
		void setMach(double m) {
			mach = m;
			pRatio = p0Ratio * p0OverPInf / isentropicPressureRatio(m);
			tRatio = t0OverTInf / (1.0 + 0.5 * (GAMMA - 1.0) * m * m);
		}

		LocalConditions at(double x) {
			return new LocalConditions(x, mach, pRatio, tRatio,
					computeDynamicPressureRatio(mach, freestreamMach, pRatio));
		}
	}

	/** Isentropic p0/p at Mach m. */
	private static double isentropicPressureRatio(double m) {
		return Math.pow(1.0 + 0.5 * (GAMMA - 1.0) * m * m, GAMMA / (GAMMA - 1.0));
	}

	/**
	 * March along the body computing post-shock flow conditions at each station.
	 * <p>
	 * Algorithm:
	 * 1. At the nose tip, compute the initial shock (Taylor-Maccoll cone shock for the
	 *    tip half-angle, or the surface state behind its detached shock, detachedNoseShock)
	 * 2. March downstream, tracking local surface angle changes
	 * 3. Where the surface turns away from flow (convex): Prandtl-Meyer expansion
	 * 4. Where the surface turns into flow (concave): oblique shock compression, or a
	 *    normal shock when the turn exceeds the attached-shock limit
	 * 5. Downstream of a corner onto a cylindrical body: the corner expansion (or
	 *    compression) is followed by pressure recovery toward freestream static
	 *    pressure, per the second-order shock-expansion method
	 *    ({@link #recoveryLength}). The total-pressure loss of the shocks crossed is
	 *    kept, so the recovered Mach number ends slightly below freestream.
	 * <p>
	 * The axial station layout depends on the geometry only, never on Mach, which
	 * the {@link Cache} relies on.
	 *
	 * @param mach      freestream Mach number
	 * @param bodyChain ordered symmetric components nose-to-tail
	 * @return list of LocalConditions sorted by axial position
	 */
	private static List<LocalConditions> computeStations(double mach,
			List<SymmetricComponent> bodyChain) {
		return computeStations(mach, bodyChain, new ChainPositions(bodyChain));
	}

	/**
	 * Fore-end axial positions of the components of a body chain, as computeStations reads
	 * them (the first absolute instance location). They depend on the geometry only, not on
	 * the Mach number, so a {@link Cache} evaluates them once for all of its Mach nodes.
	 */
	private static final class ChainPositions {
		final List<SymmetricComponent> chain;
		/** Whether the component has an absolute location (computeStations skips it if not). */
		final boolean[] located;
		final double[] x;

		ChainPositions(List<SymmetricComponent> chain) {
			this.chain = chain;
			this.located = new boolean[chain.size()];
			this.x = new double[chain.size()];
			for (int i = 0; i < chain.size(); i++) {
				CoordinateIF[] absCoords = chain.get(i).toAbsolute(Coordinate.NUL);
				if (absCoords != null && absCoords.length > 0) {
					located[i] = true;
					x[i] = absCoords[0].getX();
				}
			}
		}
	}

	private static List<LocalConditions> computeStations(double mach,
			List<SymmetricComponent> bodyChain, ChainPositions positions) {
		List<LocalConditions> stations = new ArrayList<>();

		FlowState flow = new FlowState(mach);

		// Direction of the surface stream (rad from the axis): the surface angle, except on a
		// separated aft-facing surface, where it is the free-shear-layer angle.
		double prevSurfaceAngle = 0;
		// Mach number where the current aft-facing run began, NaN while not on one.
		double aftStartMach = Double.NaN;
		boolean hadInitialShock = false;

		// Active pressure recovery along consecutive cylindrical segments: the
		// relaxation p(x) = 1 + (p2 - 1) * exp(-(x - x2) / lambda) started at x2.
		boolean recovering = false;
		double recoveryX = 0;
		double recoveryP = 1.0;
		double recoveryLambda = 1.0;

		for (int chainIndex = 0; chainIndex < bodyChain.size(); chainIndex++) {
			SymmetricComponent comp = bodyChain.get(chainIndex);
			if (!positions.located[chainIndex]) {
				continue;
			}
			double compX = positions.x[chainIndex];
			double compLength = comp.getLength();

			if (compLength < 1e-6) {
				continue;
			}

			// Determine if this is a nose/transition or body tube
			boolean isTransition = (comp instanceof Transition) && !(comp instanceof BodyTube);

			if (isTransition) {
				recovering = false;
				Transition trans = (Transition) comp;
				double r0 = trans.getForeRadius();
				double r1 = trans.getAftRadius();

				// Nose cone (r0 < r1): compute initial shock at tip
				if (r0 < r1 && !hadInitialShock) {
					double tipAngle = computeTipHalfAngle(trans);
					if (tipAngle > MIN_TURN_ANGLE && mach > 1.0) {
						hadInitialShock = noseShock(flow, tipAngle);
					}
					// For marching consistency, prevSurfaceAngle starts at tipAngle.
					// For shaped noses (ogive, Von Karman) the local slope at x=0 is
					// much larger than tipAngle = arctan(R/L), but clamping (below)
					// prevents that from triggering a spurious compression at the first strip.
					prevSurfaceAngle = tipAngle;
				}

				// Whether this component is the initial nose cone (fore tip, r0≈0).
				// Its surface must only EXPAND the flow (slope decreasing from tip to base).
				// Spurious compression shocks caused by tip-slope singularities in shaped
				// noses (Von Karman, power series) are suppressed by clamping surfAngle ≤
				// prevSurfaceAngle in the loop below. This is NOT applied to mid-body
				// shoulder transitions (which legitimately create compression shocks).
				boolean isInitialNoseCone = (r0 < 1e-6 && r1 > 0);

				// March along the transition surface
				int N = STRIPS_PER_COMPONENT;
				double dx = compLength / N;
				for (int i = 0; i <= N; i++) {
					double xLocal = i * dx;
					double xAbs = compX + xLocal;

					// Compute local surface angle
					double surfAngle = computeSurfaceAngle(trans, xLocal, compLength);

					// For initial nose cones only: clamp surface angle to be non-increasing.
					// Shaped noses (Von Karman, ogive, power series) have a large local slope
					// near x=0 that exceeds tipAngle = arctan(R/L). Without clamping, the
					// first strip would see prevSurfaceAngle < surfAngle → turnAngle < 0
					// (compression), triggering a detached shock even though the nose has an
					// attached shock. Clamping enforces the physical reality that a convex
					// nose can only expand the flow after the initial tip shock.
					if (isInitialNoseCone) {
						surfAngle = Math.min(surfAngle, prevSurfaceAngle);
					}

					// On an aft-facing surface the stream separates once it has turned by the
					// Chapman-Korst angle and then runs along the free shear layer instead of
					// the wall (separationTurnAngle); the flow direction, not the surface,
					// sets the turning here and at the reattachment corner downstream.
					double flowAngle = surfAngle;
					if (surfAngle < 0) {
						if (Double.isNaN(aftStartMach)) {
							aftStartMach = Math.max(flow.mach, 1.0);
						}
						flowAngle = Math.max(surfAngle, -separationTurnAngle(aftStartMach));
					} else {
						aftStartMach = Double.NaN;
					}

					// Compute turning from previous station
					double turnAngle = prevSurfaceAngle - flowAngle;
					if (flow.mach < 1.0 && turnAngle > MIN_TURN_ANGLE) {
						// Subsonic surface flow behind a detached (normal) shock accelerates to
						// sonic speed where the surface first turns away from it and expands
						// supersonically beyond, as on a blunt body (Anderson, "Modern
						// Compressible Flow", sec. 4.16 / 12.6) -- the rule already applied at a
						// corner onto a cylinder below. Without it a shaped nose (ogive, Haack,
						// ellipsoid, power) behind a detached tip shock never re-expanded, while
						// just above the detachment Mach, where the attached cone shock leaves
						// the surface flow at about M 1, the same nose expanded by the full
						// tip angle: the local Mach at the shoulder jumped (e.g. 1.0 -> 1.57
						// for an L/D 2 ellipsoid at M 1.19) and with it the CNa of fins behind.
						flow.setMach(1.0);
					}
					turn(flow, turnAngle);

					stations.add(flow.at(xAbs));
					prevSurfaceAngle = flowAngle;
				}
			} else {
				// Cylindrical segment (body tube): surface angle 0
				double radius = (comp instanceof BodyTube) ? ((BodyTube) comp).getOuterRadius()
						: comp.getForeRadius();
				double turnAngle = prevSurfaceAngle;

				if (!recovering || Math.abs(turnAngle) > MIN_TURN_ANGLE) {
					// Corner onto the cylinder. Behind a detached (normal) shock or a
					// detached compression the surface flow is subsonic and accelerates
					// to sonic at the shoulder before turning the corner, as on a blunt
					// body (Anderson, "Modern Compressible Flow", sec. 4.16 / 12.6).
					if (flow.mach < 1.0) {
						flow.setMach(1.0);
					}
					double upstreamMach = flow.mach;
					turn(flow, turnAngle);

					recovering = true;
					recoveryX = compX;
					recoveryP = flow.pRatio;
					recoveryLambda = recoveryLength(upstreamMach, turnAngle, flow, radius);
				}

				// Fixed (Mach-independent) station spacing of a quarter diameter over the
				// first RECOVERY_SAMPLE_CALIBERS calibers, then the segment end.
				double spacing = 0.5 * radius;
				int nSamples = (int) Math.ceil(RECOVERY_SAMPLE_CALIBERS * 2 * radius / spacing);
				for (int k = 0; k <= nSamples; k++) {
					double s = k * spacing;
					if (s >= compLength) {
						break;
					}
					stations.add(recoveredState(flow, compX + s, recoveryX, recoveryP, recoveryLambda));
				}
				stations.add(recoveredState(flow, compX + compLength, recoveryX, recoveryP, recoveryLambda));

				prevSurfaceAngle = 0;
				aftStartMach = Double.NaN;
			}
		}

		return stations;
	}

	/**
	 * Apply the initial nose shock to the flow state.
	 *
	 * @return true if a shock was applied
	 */
	private static boolean noseShock(FlowState flow, double tipAngle) {
		double mach = flow.freestreamMach;
		// Wherever a wedge of the tip angle is attached, the cone is attached too, with a shock
		// weaker than the wedge's (three-dimensional relief). For cones under about 1.5 deg
		// the weak root lies within the Taylor-Maccoll root-search tolerance of the Mach angle
		// and the solver reports a detached shock or the strong root, as
		// SymmetricComponentCalc.calculateConeSurfaceCp already guards for the nose pressure.
		// Here that sent the surface flow through a normal shock: the 0.9 deg equivalent cone
		// of a long blunt-truncated nose switched between M 0.65 and 1.65 at the surface with
		// 0.002 of freestream Mach, and the fin CNa behind it by 15 % (fuzz round 4, seed
		// 9003043). Linearised slender-cone theory is exact in that limit.
		boolean wedgeAttached = tipAngle < ObliqueShockSolver.maxDeflectionAngle(mach, GAMMA);
		try {
			ObliqueShockSolver.ObliqueShockResult result =
					ObliqueShockSolver.solveCone(mach, tipAngle, GAMMA);
			if (wedgeAttached
					&& result.beta > ObliqueShockSolver.betaFromTheta(mach, tipAngle, GAMMA, true) + 1e-9) {
				return slenderConeShock(flow, tipAngle);
			}
			if (Double.isFinite(result.m2) && result.m2 > 0
					&& Double.isFinite(result.pressureRatio)
					&& Double.isFinite(result.temperatureRatio)) {
				flow.mach = result.m2;
				flow.pRatio = result.pressureRatio;
				flow.tRatio = result.temperatureRatio;
				flow.p0Ratio = result.totalPressureRatio;
				return true;
			}
			log.debug("Non-finite nose cone shock result: m2={}, pRatio={}, tRatio={} — skipping",
					result.m2, result.pressureRatio, result.temperatureRatio);
			return false;
		} catch (IllegalArgumentException e) {
			if (wedgeAttached) {
				return slenderConeShock(flow, tipAngle);
			}
			return detachedNoseShock(flow, tipAngle);
		}
	}

	/**
	 * Surface state on the equivalent cone of the nose behind its detached bow shock
	 * ({@link SymmetricComponentCalc#detachedConeSurface}): the Modified Newtonian surface
	 * pressure re-anchored at the cone detachment point, with the total pressure carried by the
	 * same fraction from the cone shock at detachment to the normal shock of a 90 deg face, so
	 * the surface stream is continuous through detachment. A normal shock is the fallback for a
	 * non-finite state.
	 *
	 * @return true if a shock was applied
	 */
	private static boolean detachedNoseShock(FlowState flow, double tipAngle) {
		double[] surface = SymmetricComponentCalc.detachedConeSurface(flow.freestreamMach, tipAngle);
		if (!(Double.isFinite(surface[0]) && surface[0] > 0 && Double.isFinite(surface[1]) && surface[1] > 0)) {
			return normalShock(flow);
		}
		flow.p0Ratio = surface[1];
		flow.setStaticPressure(surface[0]);
		return true;
	}

	/**
	 * Surface state behind the nearly isentropic shock of a slender cone: the linearised
	 * surface pressure Cp = delta^2 (2 ln(2 / (beta delta)) - 1) (von K&aacute;rm&aacute;n &amp;
	 * Moore 1932; Ashley &amp; Landahl, "Aerodynamics of Wings and Bodies", 1965, Ch. 6; the same
	 * law as SymmetricComponentCalc.slenderConeCp), reached isentropically from freestream.
	 *
	 * @return true (the state is always applied)
	 */
	private static boolean slenderConeShock(FlowState flow, double tipAngle) {
		double mach = flow.freestreamMach;
		double beta = Math.sqrt(Math.max(mach * mach - 1.0, 1e-12));
		double cp = Math.max(0.0, tipAngle * tipAngle * (2.0 * Math.log(2.0 / (beta * tipAngle)) - 1.0));
		flow.setStaticPressure(1.0 + 0.5 * GAMMA * mach * mach * cp);
		return true;
	}

	/**
	 * Turn the (supersonic) flow by {@code turnAngle}: positive turns away from the
	 * flow expand it (Prandtl-Meyer), negative turns compress it through an oblique
	 * shock. A compression beyond the attached-shock limit falls back to a normal
	 * shock, which bounds the pressure rise of the detached shock ahead of the corner
	 * (e.g. a 5 deg flare at M 1.2, where theta_max is 3.9 deg).
	 */
	private static void turn(FlowState flow, double turnAngle) {
		if (Math.abs(turnAngle) <= MIN_TURN_ANGLE || flow.mach < 1.0) {
			return;
		}
		if (turnAngle > 0) {
			try {
				// The Prandtl-Meyer fan is bounded: as nu -> nu_max (130.45 deg for gamma 1.4) the
				// stream expands to vacuum, M -> infinity and p, T -> 0 (Anderson, "Modern
				// Compressible Flow", sec. 4.14). A steep contraction -- the vertical end of an
				// ellipsoid shoulder, say -- asks the march for more turning than a hypersonic
				// stream has left, and the solver then returned M ~ 1e154 or Infinity, with
				// p = T = 0 at the station. The pressure recovery that follows divided by that
				// zero, and every station behind it was Infinity or NaN (or Mach 0 behind the
				// normal shock the march then put on the infinite-Mach stream), so the fins aft
				// of the shoulder took a NaN CNa (fuzz campaign seed 1001202, M 6.06-9.3).
				// Long before that limit the perfect-gas expansion stops describing air: below
				// about a tenth of ambient temperature (some 20-30 K) the expanded flow would be
				// under the condensation point of nitrogen, and the real flow has separated from
				// the corner anyway. The fan is therefore cut where the static temperature falls
				// to MIN_EXPANSION_TEMPERATURE_RATIO of freestream, which leaves every ordinary
				// expansion (boattails, shoulders at moderate Mach) untouched.
				if (flow.mach >= flow.expansionMachLimit()) {
					return;
				}
				double nuLimit = flow.expansionNuLimit();
				double nu1 = PrandtlMeyerExpansion.nu(flow.mach, GAMMA);
				double effectiveTurn = Math.min(turnAngle, nuLimit - nu1);
				// = PrandtlMeyerExpansion.downstreamMach(flow.mach, effectiveTurn, GAMMA) (M >= 1
				// here), reusing nu1 = nu(M) instead of evaluating it a second time
				if (effectiveTurn < 0.0) {
					throw new IllegalArgumentException("Expansion angle must be >= 0, got " + effectiveTurn);
				}
				double newMach = effectiveTurn == 0.0 ? flow.mach
						: PrandtlMeyerExpansion.machFromNu(nu1 + effectiveTurn, GAMMA);
				if (Double.isFinite(newMach) && newMach > 0) {
					flow.setMach(newMach);
				} else {
					log.debug("Non-finite expansion result: M={}, turn={} — skipping", flow.mach, turnAngle);
				}
			} catch (IllegalArgumentException e) {
				log.debug("PM expansion failed: {}", e.getMessage());
			}
			return;
		}

		double compression = -turnAngle;
		if (flow.mach <= 1.0) {
			normalShock(flow);
			return;
		}
		try {
			ObliqueShockSolver.ObliqueShockResult result = compressionShock(flow.mach, compression);
			if (Double.isFinite(result.m2) && result.m2 > 0
					&& Double.isFinite(result.pressureRatio)
					&& Double.isFinite(result.temperatureRatio)
					&& Double.isFinite(result.totalPressureRatio)) {
				flow.pRatio *= result.pressureRatio;
				flow.tRatio *= result.temperatureRatio;
				flow.p0Ratio *= result.totalPressureRatio;
				flow.mach = result.m2;
			} else {
				log.debug("Non-finite oblique shock result: m2={} — skipping", result.m2);
			}
		} catch (IllegalArgumentException e) {
			log.debug("Oblique shock failed at M={}: {}; using a normal shock", flow.mach, e.getMessage());
			normalShock(flow);
		}
	}

	/**
	 * State behind the shock that turns a supersonic stream at Mach {@code m1} into a concave
	 * corner of {@code compression} rad, continuous through shock detachment.
	 * <p>
	 * Up to the maximum deflection theta_max(M) it is the weak oblique shock. Beyond it the
	 * shock stands detached ahead of the corner and is curved; the streamline along the wall
	 * crosses its strong part. The wall-streamline wave angle is taken to move linearly in
	 * the excess turn from the wave angle at maximum deflection (incipient detachment, where
	 * the detached shock collapses onto the attached one) to 90 deg (a forward-facing step,
	 * whose bow shock is normal ahead of the face), and the state is the strong-branch
	 * oblique shock at that angle. The wall pressure is thereby continuous through
	 * detachment, as Vincenti &amp; Wagoner found for the wedge (NACA Report 1095, 1952), and
	 * reaches the normal-shock value for a 90 deg step. Switching straight to a normal shock
	 * at theta_max, as before, dropped the local Mach behind the corner from about 1 to the
	 * normal-shock value (0.48 at M 2.9) in one Mach step, and with it the CNa of fins
	 * behind a flare or reducer.
	 *
	 * @param m1          upstream Mach number (&gt; 1)
	 * @param compression turning angle into the flow (rad, &gt; 0)
	 * @return the post-shock state
	 */
	static ObliqueShockSolver.ObliqueShockResult compressionShock(double m1, double compression) {
		double thetaMax = ObliqueShockSolver.maxDeflectionAngle(m1, GAMMA);
		if (compression <= thetaMax) {
			return ObliqueShockSolver.solve(m1, compression, GAMMA, true);
		}
		double betaAtMax = ObliqueShockSolver.betaFromTheta(m1, thetaMax, GAMMA, true);
		double excess = Math.min(1.0, (compression - thetaMax) / (0.5 * Math.PI - thetaMax));
		double beta = betaAtMax + excess * (0.5 * Math.PI - betaAtMax);
		return ObliqueShockSolver.solveFromBeta(m1, Math.min(beta, 0.5 * Math.PI), GAMMA);
	}

	/**
	 * Largest turn (rad) away from the axis that the flow follows on an aft-facing surface
	 * (a boattail or reducer) reached at Mach {@code m1}: the free-shear-layer turning angle
	 * of the Chapman-Korst model of separated flow behind a rearward-facing step.
	 * <p>
	 * A turbulent stream cannot follow a steep aft-facing surface down into a vacuum: it
	 * separates, the separated region settles at a dead-air (base) pressure p_b, and the
	 * outer stream turns only by the Prandtl-Meyer angle that expands it from M1 to the Mach
	 * Mj at which p = p_b, then reattaches on the surface downstream through a shock turning
	 * it back by the same angle. Korst's reattachment ("escape") criterion fixes p_b: the
	 * dividing streamline of the constant-pressure mixing layer, with velocity ratio
	 * phi_d = u_d/u_j = 0.587 (fully turbulent jet mixing, Korst, J. Appl. Mech. 23, 1956,
	 * pp. 593-600; Korst, Page &amp; Childs, ME-TN-392-1, 1955), is brought to rest by the
	 * reattachment pressure rise, so its stagnation pressure, isentropic from p_b at Crocco
	 * number phi_d C_j, equals the static pressure behind the reattachment shock. The
	 * zero-initial-boundary-layer solution is tabulated in M1 by {@link SeparationTable}: the
	 * turn is 5.0 deg at M 1, peaks at 12.4 deg near M 2.5 and falls to 5.4 deg at M 10
	 * (p_b/p_1 = 0.72, 0.40 and 0.23).
	 * <p>
	 * Following such a surface inviscidly instead expanded the stream past the maximum
	 * Prandtl-Meyer angle at the vertical aft end of an ellipsoid, Haack or power reducer
	 * (to M ~ 1e5, or a skipped turn one Mach step later) and then recompressed it through a
	 * 90 deg normal shock onto the next tube, so the local Mach at fins behind such a reducer
	 * jumped between 0 and about 3.
	 *
	 * @param m1 Mach number at the start of the aft-facing surface
	 * @return the separation turning angle (rad)
	 */
	static double separationTurnAngle(double m1) {
		return SeparationTable.get(m1);
	}

	/** Chapman-Korst separation turning angle, tabulated once on a Mach grid. */
	static final class SeparationTable {
		private static final double M_MIN = 1.0;
		private static final double M_MAX = 30.0;
		private static final double DM = 0.02;
		/** Dividing-streamline velocity ratio of turbulent constant-pressure mixing (Korst). */
		static final double PHI_D = 0.587;
		private static final double[] TURN;

		static {
			int n = (int) Math.round((M_MAX - M_MIN) / DM) + 1;
			TURN = new double[n];
			for (int i = 0; i < n; i++) {
				TURN[i] = solve(M_MIN + i * DM);
			}
		}

		static double get(double m1) {
			double pos = (MathUtil.clamp(m1, M_MIN, M_MAX) - M_MIN) / DM;
			int i = Math.min((int) pos, TURN.length - 2);
			double f = pos - i;
			return TURN[i] + f * (TURN[i + 1] - TURN[i]);
		}

		/** Korst escape-criterion residual: p0 of the dividing streamline over p_b minus p_r / p_b. */
		private static double residual(double m1, double mj) {
			double turn = PrandtlMeyerExpansion.nu(mj, GAMMA) - PrandtlMeyerExpansion.nu(Math.max(m1, 1.0), GAMMA);
			double half = 0.5 * (GAMMA - 1.0) * mj * mj;
			double crocco2 = half / (1.0 + half);
			double p0dOverPb = Math.pow(1.0 - PHI_D * PHI_D * crocco2, -GAMMA / (GAMMA - 1.0));
			double prOverPb = turn > MIN_TURN_ANGLE ? compressionShock(mj, turn).pressureRatio : 1.0;
			return p0dOverPb - prOverPb;
		}

		/** Turning angle for approach Mach m1: bisection on the jet Mach in (m1, 1000). */
		private static double solve(double m1) {
			double lo = Math.max(m1, 1.0) + 1e-9;
			double hi = 1000.0;
			for (int k = 0; k < 100 && hi - lo > 1e-10 * hi; k++) {
				double mid = 0.5 * (lo + hi);
				if (residual(m1, mid) > 0) {
					lo = mid;
				} else {
					hi = mid;
				}
			}
			double mj = 0.5 * (lo + hi);
			return PrandtlMeyerExpansion.nu(mj, GAMMA) - PrandtlMeyerExpansion.nu(Math.max(m1, 1.0), GAMMA);
		}
	}

	/**
	 * Apply a normal shock at the current local Mach number.
	 *
	 * @return true if it was applied
	 */
	private static boolean normalShock(FlowState flow) {
		double m1 = flow.mach;
		if (m1 <= 1.0) {
			return false;
		}
		double m2 = NormalShockRelations.downstreamMach(m1, GAMMA);
		double p = NormalShockRelations.pressureRatio(m1, GAMMA);
		double t = NormalShockRelations.temperatureRatio(m1, GAMMA);
		double p0 = NormalShockRelations.totalPressureRatio(m1, GAMMA);
		if (!(Double.isFinite(m2) && m2 > 0 && Double.isFinite(p) && Double.isFinite(t) && Double.isFinite(p0))) {
			log.debug("Non-finite normal shock at M={} — keeping upstream state", m1);
			return false;
		}
		flow.mach = m2;
		flow.pRatio *= p;
		flow.tRatio *= t;
		flow.p0Ratio *= p0;
		return true;
	}

	/**
	 * Characteristic length of the pressure recovery downstream of a corner onto a
	 * cylinder.
	 * <p>
	 * Second-order shock-expansion method (Syvertson &amp; Dennis, NACA TR 1328, 1957):
	 * downstream of a corner the surface pressure relaxes exponentially toward the
	 * tangent-cone pressure p_c, which for a cylinder is the freestream pressure,
	 * <pre>
	 *   p = p_c - (p_c - p_2) exp(-eta),  eta = (dp/ds)_2 (s - s_2) / (p_c - p_2)
	 *   (dp/ds)_2 = (B_2 / r) ((Omega_1 / Omega_2) sin(delta_1) - sin(delta_2))
	 *   B = gamma p M^2 / (2 (M^2 - 1))
	 *   Omega = (1/M) [(1 + (gamma-1)/2 M^2) / ((gamma+1)/2)]^((gamma+1)/(2(gamma-1)))
	 * </pre>
	 * (TN 3527 / TR 1328 eq. (4)) with delta_2 = 0 on the cylinder. The upstream
	 * pressure-gradient term of the method is omitted (zero on a cone, the dominant case).
	 * Omega_2 grows quickly with the expanded Mach number, so the recovery length grows with
	 * Mach: about 1.2 diameters for a 3:1 cone-cylinder at M 1.5 and 1.6 at M 2. The result
	 * is bounded to
	 * [{@link #MIN_RECOVERY_CALIBERS}, {@link #MAX_RECOVERY_CALIBERS}] diameters, the
	 * upper bound standing in for the method's infinite length where the corner angle
	 * vanishes (e.g. a tangent ogive with an over-expanded shoulder).
	 *
	 * @param upstreamMach Mach number just upstream of the corner
	 * @param delta1       surface angle just upstream of the corner (rad, positive = expansion)
	 * @param flow         flow state just downstream of the corner
	 * @param radius       cylinder radius (m)
	 * @return recovery length (m)
	 */
	private static double recoveryLength(double upstreamMach, double delta1, FlowState flow, double radius) {
		return recoveryLength(upstreamMach, delta1, flow.mach, flow.pRatio, radius);
	}

	/**
	 * {@link #recoveryLength(double, double, FlowState, double)} with the downstream state
	 * given as Mach number {@code m2} and static pressure {@code p2} over freestream.
	 */
	static double recoveryLength(double upstreamMach, double delta1, double m2, double p2, double radius) {
		double diameter = 2.0 * radius;
		double maxLength = MAX_RECOVERY_CALIBERS * diameter;
		double minLength = MIN_RECOVERY_CALIBERS * diameter;
		double deficit = 1.0 - p2;
		double lambda = maxLength;
		if (m2 > 1.0 && radius > 0) {
			double b2 = GAMMA * p2 * m2 * m2 / (2.0 * (m2 * m2 - 1.0));
			double dpds = b2 / radius * omega(upstreamMach) / omega(m2) * Math.sin(delta1);
			double candidate = deficit / dpds;
			if (candidate > 0 && Double.isFinite(candidate)) {
				lambda = candidate;
			}
		}
		return Math.max(minLength, Math.min(maxLength, lambda));
	}

	/** Omega(M) of the second-order shock-expansion method (NACA TR 1328). */
	private static double omega(double m) {
		double base = (1.0 + 0.5 * (GAMMA - 1.0) * m * m) / (0.5 * (GAMMA + 1.0));
		return Math.pow(base, (GAMMA + 1.0) / (2.0 * (GAMMA - 1.0))) / m;
	}

	/**
	 * Station on a cylindrical segment during pressure recovery. The static pressure
	 * relaxes toward freestream; Mach and temperature follow isentropically from the
	 * total pressure and total temperature of the local flow. The flow state is
	 * updated to the returned station.
	 */
	private static LocalConditions recoveredState(FlowState flow, double x, double recoveryX,
			double recoveryP, double recoveryLambda) {
		double p = 1.0 + (recoveryP - 1.0) * Math.exp(-(x - recoveryX) / recoveryLambda);
		flow.setStaticPressure(p);
		return flow.at(x);
	}

	/**
	 * Compute the effective cone half-angle of a transition (nose cone) for shock
	 * calculations.
	 *
	 * <p>Uses the base half-angle {@code arctan(R/L)} rather than sampling the
	 * local surface slope at the tip. Sampling at {@code dx = length * 1e-4}
	 * gives {@code dr/dx → ∞} for Von Karman and ogive shapes (their radius
	 * profile has infinite slope at the mathematical tip where r = 0), which
	 * incorrectly returns angles near 90° and triggers a detached-shock fallback
	 * even for physically slender, attached-shock noses at M 2-4.
	 *
	 * <p>For a cone, {@code arctan(R/L)} is the exact half-angle. For shaped
	 * noses it is the equivalent slant angle that governs whether the shock
	 * attaches, which is the conservative quantity needed here.
	 */
	private static double computeTipHalfAngle(Transition trans) {
		double length = trans.getLength();
		if (length < 1e-6) return 0;

		double r0 = trans.getForeRadius();
		double r1 = trans.getAftRadius();
		// Use the overall base half-angle arctan((r1-r0)/L) as the effective
		// cone half-angle.  For cones this is exact; for ogive/Von Karman it is
		// the physically meaningful slant angle that determines shock attachment.
		return Math.atan2(r1 - r0, length);
	}

	/**
	 * Compute the local surface tangent angle at position x along a transition.
	 * Angle is measured from the axis: positive when the surface flares outward
	 * (radius increasing, e.g. nose cone, outward shoulder), negative when it
	 * tapers inward (radius decreasing, e.g. boattail, reducer transition).
	 * <p>
	 * The negative-angle case is essential: at supersonic speeds, the body
	 * marching loop uses the change in surface angle (turnAngle = prevSurfaceAngle
	 * − surfAngle) to decide between Prandtl–Meyer expansion (turnAngle &gt; 0)
	 * and oblique shock (turnAngle &lt; 0). For a boattail entering after a
	 * body tube, prevSurfaceAngle = 0 and surfAngle is the negative boattail
	 * half-angle, so turnAngle = +|halfAngle| correctly routes the corner to
	 * the expansion branch. Clamping negative angles to 0 here used to suppress
	 * the boattail expansion entirely and — at the next iteration after a tip
	 * angle was set on a non-nose transition — produced a phantom oblique
	 * shock with the full half-angle as the requested compression, exceeding
	 * theta-max near M=1 and spamming "shock detachment" warnings.
	 */
	private static double computeSurfaceAngle(Transition trans, double xLocal,
			double compLength) {
		double dx = compLength * 1e-4;
		dx = Math.max(dx, 1e-6);

		// Both points stay strictly inside the component. Transition.getRadius returns the exact
		// aft radius at x >= length but evaluates the (clipped) shape formula just ahead of it,
		// and the clip length is only solved to 0.1 mm (Transition.CLIP_PRECISION), so at the
		// small aft end of a clipped reducer the two differ by up to that much radius over a
		// 1e-4-length step. The difference straddling x = length then reported a surface angle
		// of up to +-90 deg at the last strip: a spurious strong compression followed by a
		// Prandtl-Meyer expansion of some 60 deg from sonic at the corner onto the next tube,
		// which put a station Mach of 3.4-5.8 at fins behind ellipsoid and Haack reducers at
		// any freestream Mach (fuzz round 4, seeds 5024119 and 5030119).
		double x1 = Math.max(0, xLocal - dx / 2);
		double x2 = Math.min(compLength * (1 - 1e-9), xLocal + dx / 2);
		if (x2 <= x1) {
			x1 = Math.max(0, x2 - dx);
		}
		if (x2 <= x1) return 0;

		double r1 = trans.getRadius(x1);
		double r2 = trans.getRadius(x2);
		return Math.atan2(r2 - r1, x2 - x1);
	}

	/**
	 * Estimate the turbulent boundary layer momentum thickness at axial
	 * position {@code x} from the nose tip.
	 * <p>
	 * Uses the turbulent flat-plate approximation:
	 * <pre>
	 *   theta_BL = 0.036 * x / Re_x^0.2
	 * </pre>
	 * where {@code Re_x = rho * V * x / mu}.
	 * <p>
	 * This is needed by the ESDU 66011 forward-facing step drag model
	 * (Phase 7d) and the protuberance interference penalty (Phase 7c).
	 *
	 * @param x          axial distance from the nose (meters)
	 * @param conditions current flight conditions (for velocity, density, viscosity)
	 * @return estimated momentum thickness (meters), always >= 0
	 */
	public static double getMomentumThicknessAt(double x,
			FlightConditions conditions) {
		if (x <= 0 || conditions.getVelocity() < 1e-6) {
			return 0;
		}
		double nu = conditions.getAtmosphericConditions().getKinematicViscosity();
		if (nu <= 0) {
			return 0;
		}
		double Re_x = conditions.getVelocity() * x / nu;
		if (Re_x < 1.0) {
			return 0;
		}
		return 0.036 * x / Math.pow(Re_x, 0.2);
	}

	// ---- Multi-body shock interference (Phase 7a) ----

	/**
	 * Result of inter-body shock impingement computation.
	 */
	public static class InterBodyImpingement {
		/** Axial position of impingement on the core body (meters from nose). */
		public final double xImpinge;
		/** Interference drag coefficient increment (referenced to S_ref). */
		public final double deltaCd;
		/** Side force coefficient (non-zero for asymmetric configurations). */
		public final double cySide;

		public InterBodyImpingement(double xImpinge, double deltaCd, double cySide) {
			this.xImpinge = xImpinge;
			this.deltaCd = deltaCd;
			this.cySide = cySide;
		}
	}

	/**
	 * Compute the inter-body shock impingement for a strap-on booster
	 * relative to the core stage.
	 * <p>
	 * At supersonic speeds, each body generates a bow shock at its nose.
	 * The Mach cone half-angle is mu = asin(1/M). If the lateral separation
	 * between core and booster is {@code s}, the impingement location on the
	 * core is:
	 * <pre>
	 *   x_impinge = (s - r_core - r_booster) / tan(mu)
	 * </pre>
	 *
	 * @param mach          freestream Mach number (must be > 1)
	 * @param separation    center-to-center distance between core and booster (m)
	 * @param rCore         core body radius (m)
	 * @param rBooster      booster body radius (m)
	 * @param boosterLength length of the booster body (m)
	 * @param sRef          reference area (m^2)
	 * @param gamma         ratio of specific heats
	 * @return impingement result, or null if no impingement
	 */
	public static InterBodyImpingement computeInterBodyImpingement(
			double mach, double separation, double rCore, double rBooster,
			double boosterLength, double sRef, double gamma) {
		if (mach <= 1.0 || separation <= 0 || rCore <= 0 || rBooster <= 0
				|| boosterLength <= 0 || sRef <= 0) {
			return null;
		}

		double gap = separation - rCore - rBooster;
		if (gap <= 0) {
			return null;
		}

		double mu = Math.asin(1.0 / mach);
		double tanMu = Math.tan(mu);
		if (tanMu < 1e-12) {
			return null;
		}

		double xImpinge = gap / tanMu;
		if (xImpinge > boosterLength) {
			return null;
		}

		double deflectionAngle = mu;

		double pressureRatio;
		try {
			ObliqueShockSolver.ObliqueShockResult result =
					ObliqueShockSolver.solve(mach, deflectionAngle, gamma, true);
			pressureRatio = result.pressureRatio;
		} catch (IllegalArgumentException e) {
			try {
				pressureRatio = NormalShockRelations.pressureRatio(mach, gamma);
			} catch (Exception e2) {
				return null;
			}
		}

		double cp = (pressureRatio - 1.0) / (0.5 * gamma * mach * mach);
		double aImpinge = Math.PI * rBooster * rCore;
		double deltaCd = cp * aImpinge / sRef;

		return new InterBodyImpingement(xImpinge, Math.max(0, deltaCd), 0);
	}

	/**
	 * Compute dynamic pressure ratio q_local / q_freestream.
	 * <p>
	 * q = 0.5 * rho * V^2 = 0.5 * gamma * p * M^2
	 * <p>
	 * Therefore q_local/q_free = (p_local/p_free) * (M_local/M_free)^2
	 */
	private static double computeDynamicPressureRatio(double localMach,
			double freestreamMach, double pressureRatio) {
		return pressureRatio * (localMach * localMach) / (freestreamMach * freestreamMach);
	}
}
