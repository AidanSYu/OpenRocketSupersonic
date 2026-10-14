package info.openrocket.core.aerodynamics.shocks;

import java.util.concurrent.ConcurrentHashMap;

/**
 * Oblique shock relations: theta-beta-Mach equation and post-shock conditions.
 * <p>
 * Given a freestream Mach number and a deflection angle (wedge/cone half-angle),
 * computes the shock wave angle and all downstream flow properties.
 * <p>
 * The theta-beta-Mach relation is transcendental and solved iteratively
 * using bisection for robustness.
 * <p>
 * Reference: NACA Report 1135 — "Equations, Tables, and Charts for
 * Compressible Flow" (Ames Research Staff, 1953).
 */
public final class ObliqueShockSolver {

	/** Ratio of specific heats for air */
	public static final double GAMMA_AIR = NormalShockRelations.GAMMA_AIR;

	/** Convergence tolerance for Newton iterations */
	private static final double TOL = 1e-12;

	/** Maximum Newton iterations */
	private static final int MAX_ITER = 100;

	/**
	 * Relative local-error tolerance of the adaptive Taylor-Maccoll integration.
	 * 1e-9 reproduces the cone shock angles and surface conditions of the former
	 * 1e-12 setting to better than 1e-8 relative (checked against the NACA 1135
	 * Chart 5 cone cases in ConeShockSolverPerformanceTest) at a fraction of the cost.
	 */
	private static final double TM_TOL = 1e-9;

	/** Convergence tolerance on the cone shock angle (radians). */
	private static final double CONE_BETA_TOL = 1e-11;

	/** Number of scan intervals used to bracket the cone shock when the wedge is detached. */
	private static final int CONE_SCAN_STEPS = 40;

	/**
	 * Largest cone half-angle that can carry an attached shock at any Mach number
	 * (gamma = 1.4, M -> infinity limit of the Taylor-Maccoll solution, NACA 1135 Chart 5).
	 */
	private static final double MAX_ATTACHED_CONE_ANGLE = Math.toRadians(57.6);

	/** Entries per generation of the cone-shock caches (each holds at most twice this). */
	private static final int CONE_CACHE_GENERATION = 4096;

	/** Key of the cone shock angle cache: the exact bits of the inputs (record equality). */
	private record ConeKey(double m1, double coneAngle, double gamma) {
	}

	/** Cone shock angle per (M1, cone angle, gamma); NaN marks a detached shock. */
	private static final ConeCache<Double> CONE_BETA_CACHE = new ConeCache<>();

	/** Cone surface solution per (M1, cone angle, gamma); results are immutable. */
	private static final ConeCache<ObliqueShockResult> CONE_SURFACE_CACHE = new ConeCache<>();

	/**
	 * Bounded, thread-safe memo of a pure function of a {@link ConeKey}, kept in two
	 * generations: new entries go to the young one, and when that is full it becomes the old
	 * one (the previous old one is dropped); a hit in the old generation is copied back to the
	 * young one. A cleared cache, as this once was every 2048 entries, also dropped the Mach
	 * nodes of the shock geometry that every simulation of the same rocket solves again,
	 * among the one-off keys of the nose pressure-drag solves of a flight; most cone solves of
	 * the flight corpus were such repeats.
	 * <p>
	 * A value is only ever stored under the key it was computed from, so a lookup returns
	 * either nothing or exactly what the solve would return, whatever the evaluation order or
	 * thread interleaving: a lookup racing a generation change at worst misses and solves
	 * again.
	 */
	private static final class ConeCache<V> {
		private volatile ConcurrentHashMap<ConeKey, V> young = new ConcurrentHashMap<>();
		private volatile ConcurrentHashMap<ConeKey, V> old = new ConcurrentHashMap<>();

		V get(ConeKey key) {
			V value = young.get(key);
			if (value == null) {
				value = old.get(key);
				if (value != null) {
					put(key, value);
				}
			}
			return value;
		}

		void put(ConeKey key, V value) {
			ConcurrentHashMap<ConeKey, V> y = young;
			y.put(key, value);
			if (y.size() >= CONE_CACHE_GENERATION) {
				synchronized (this) {
					if (young == y) {
						old = y;
						young = new ConcurrentHashMap<>();
					}
				}
			}
		}
	}

	// Cache for betaAtMaxDeflection — avoids repeated golden section searches
	// with the same (m1, gamma) within a single solve() call.
	//
	// The three values MUST be published together. They were previously three
	// separate non-volatile static doubles, written one at a time and read as a
	// triple; simulations run concurrently (the flight-corpus harness alone runs
	// several vehicles at once), so one thread could match another thread's
	// half-written key and take a betaMax belonging to a different Mach. That
	// misclassifies weak vs. strong shock solutions non-deterministically.
	// Holding them in a single immutable object behind one volatile reference
	// makes the read atomic without locking.
	private static final class BetaMaxCacheEntry {
		final double m1;
		final double gamma;
		final double result;

		BetaMaxCacheEntry(double m1, double gamma, double result) {
			this.m1 = m1;
			this.gamma = gamma;
			this.result = result;
		}
	}

	private static volatile BetaMaxCacheEntry betaMaxCache = null;

	private ObliqueShockSolver() {
		// Utility class
	}

	/**
	 * Result of an oblique shock calculation.
	 */
	public static class ObliqueShockResult {
		/** Shock wave angle in radians */
		public final double beta;
		/** Flow deflection angle in radians */
		public final double theta;
		/** Upstream Mach number */
		public final double m1;
		/** Downstream Mach number */
		public final double m2;
		/** Static pressure ratio p2/p1 */
		public final double pressureRatio;
		/** Static temperature ratio T2/T1 */
		public final double temperatureRatio;
		/** Density ratio rho2/rho1 */
		public final double densityRatio;
		/** Total pressure ratio p02/p01 */
		public final double totalPressureRatio;
		/** Whether this is the weak shock solution */
		public final boolean isWeakShock;

		public ObliqueShockResult(double beta, double theta, double m1, double m2,
				double pressureRatio, double temperatureRatio,
				double densityRatio, double totalPressureRatio, boolean isWeakShock) {
			this.beta = beta;
			this.theta = theta;
			this.m1 = m1;
			this.m2 = m2;
			this.pressureRatio = pressureRatio;
			this.temperatureRatio = temperatureRatio;
			this.densityRatio = densityRatio;
			this.totalPressureRatio = totalPressureRatio;
			this.isWeakShock = isWeakShock;
		}
	}

	// ---- Theta-Beta-Mach relation ----

	/**
	 * Compute the flow deflection angle theta from the shock angle beta
	 * and upstream Mach number.
	 * <p>
	 * tan(theta) = 2 * cot(beta) * (M1^2 * sin^2(beta) - 1) /
	 *              (M1^2 * (gamma + cos(2*beta)) + 2)
	 *
	 * @param m1    upstream Mach number (must be > 1)
	 * @param beta  shock wave angle in radians
	 * @param gamma ratio of specific heats
	 * @return flow deflection angle theta in radians
	 */
	public static double thetaFromBeta(double m1, double beta, double gamma) {
		double m1sq = m1 * m1;
		double sinB = Math.sin(beta);
		double cosB = Math.cos(beta);
		double sin2B = sinB * sinB;

		double numerator = 2.0 * cosB / sinB * (m1sq * sin2B - 1.0);
		double denominator = m1sq * (gamma + Math.cos(2.0 * beta)) + 2.0;

		return Math.atan(numerator / denominator);
	}

	/**
	 * Compute the flow deflection angle theta for air (gamma = 1.4).
	 */
	public static double thetaFromBeta(double m1, double beta) {
		return thetaFromBeta(m1, beta, GAMMA_AIR);
	}

	/**
	 * Compute the maximum deflection angle for a given Mach number.
	 * Beyond this angle, the shock detaches and becomes a bow shock.
	 *
	 * @param m1    upstream Mach number (must be > 1)
	 * @param gamma ratio of specific heats
	 * @return maximum deflection angle in radians
	 */
	public static double maxDeflectionAngle(double m1, double gamma) {
		if (m1 <= 1.0) {
			return 0.0;
		}
		double betaAtMax = betaAtMaxDeflection(m1, gamma);
		return thetaFromBeta(m1, betaAtMax, gamma);
	}

	/**
	 * Maximum deflection angle for air (gamma = 1.4).
	 */
	public static double maxDeflectionAngle(double m1) {
		return maxDeflectionAngle(m1, GAMMA_AIR);
	}

	/**
	 * Find the shock angle beta at which the deflection angle is maximized.
	 * This divides weak solutions (beta < betaMax) from strong solutions (beta > betaMax).
	 */
	private static double betaAtMaxDeflection(double m1, double gamma) {
		// Check cache — this method is called multiple times per solve() with the
		// same args. Read the reference once so the key and value cannot be torn.
		BetaMaxCacheEntry cached = betaMaxCache;
		if (cached != null
				&& Double.doubleToRawLongBits(m1) == Double.doubleToRawLongBits(cached.m1)
				&& Double.doubleToRawLongBits(gamma) == Double.doubleToRawLongBits(cached.gamma)) {
			return cached.result;
		}

		double machAngle = Math.asin(1.0 / m1);
		double lo = machAngle + 1e-10;
		double hi = Math.PI / 2.0 - 1e-10;

		// Golden section search for maximum theta
		double gr = (Math.sqrt(5.0) - 1.0) / 2.0;
		while (hi - lo > TOL) {
			double b1 = hi - gr * (hi - lo);
			double b2 = lo + gr * (hi - lo);
			double t1 = thetaFromBeta(m1, b1, gamma);
			double t2 = thetaFromBeta(m1, b2, gamma);
			if (t1 < t2) {
				lo = b1;
			} else {
				hi = b2;
			}
		}
		double result = (lo + hi) / 2.0;

		// Update cache — single volatile publish of an immutable triple.
		betaMaxCache = new BetaMaxCacheEntry(m1, gamma, result);

		return result;
	}

	// ---- Solve for shock angle beta given theta and M1 ----

	/**
	 * Solve for the oblique shock wave angle beta given upstream Mach and
	 * flow deflection angle. Returns the weak shock solution by default.
	 *
	 * @param m1    upstream Mach number (must be > 1)
	 * @param theta flow deflection angle in radians (must be > 0)
	 * @param gamma ratio of specific heats
	 * @return shock wave angle beta in radians (weak solution)
	 * @throws IllegalArgumentException if theta exceeds the maximum deflection angle
	 */
	public static double betaFromTheta(double m1, double theta, double gamma) {
		return betaFromTheta(m1, theta, gamma, true);
	}

	/**
	 * Solve for the oblique shock wave angle beta for air (gamma = 1.4).
	 */
	public static double betaFromTheta(double m1, double theta) {
		return betaFromTheta(m1, theta, GAMMA_AIR, true);
	}

	/**
	 * Solve for the oblique shock wave angle beta, choosing weak or strong solution.
	 * <p>
	 * Uses bisection for robustness. The theta(beta) curve has a single maximum
	 * at betaMax. The weak solution lies in [machAngle, betaMax] and the strong
	 * solution lies in [betaMax, pi/2].
	 *
	 * @param m1       upstream Mach number (must be > 1)
	 * @param theta    flow deflection angle in radians (must be > 0)
	 * @param gamma    ratio of specific heats
	 * @param wantWeak true for the weak shock solution, false for strong
	 * @return shock wave angle beta in radians
	 * @throws IllegalArgumentException if theta exceeds the maximum deflection angle
	 */
	public static double betaFromTheta(double m1, double theta, double gamma, boolean wantWeak) {
		if (m1 <= 1.0) {
			throw new IllegalArgumentException("Oblique shock requires M1 > 1.0, got " + m1);
		}
		if (theta <= 0.0) {
			// Zero deflection → Mach wave
			return Math.asin(1.0 / m1);
		}

		double thetaMax = maxDeflectionAngle(m1, gamma);
		if (theta > thetaMax + 1e-8) {
			throw new IllegalArgumentException(String.format(
					"Deflection angle %.4f° exceeds max %.4f° for M=%.3f (shock detachment)",
					Math.toDegrees(theta), Math.toDegrees(thetaMax), m1));
		}
		// Clamp to max if within tolerance
		if (theta > thetaMax) {
			theta = thetaMax;
		}

		double machAngle = Math.asin(1.0 / m1);
		double betaMax = betaAtMaxDeflection(m1, gamma);

		// Bisection: theta(beta) is monotonically increasing on [machAngle, betaMax] (weak)
		// and monotonically decreasing on [betaMax, pi/2] (strong)
		double lo, hi;
		if (wantWeak) {
			lo = machAngle + 1e-10;
			hi = betaMax;
		} else {
			lo = betaMax;
			hi = Math.PI / 2.0 - 1e-10;
		}

		for (int i = 0; i < MAX_ITER; i++) {
			double mid = 0.5 * (lo + hi);
			double thetaMid = thetaFromBeta(m1, mid, gamma);
			double err = thetaMid - theta;

			if (Math.abs(err) < TOL || (hi - lo) < TOL) {
				return mid;
			}

			if (wantWeak) {
				// theta increases with beta on weak branch
				if (thetaMid < theta) {
					lo = mid;
				} else {
					hi = mid;
				}
			} else {
				// theta decreases with beta on strong branch
				if (thetaMid < theta) {
					hi = mid;
				} else {
					lo = mid;
				}
			}
		}

		return 0.5 * (lo + hi);
	}

	// ---- Full oblique shock solution ----

	/**
	 * Compute all post-shock conditions for an oblique shock.
	 * <p>
	 * The oblique shock relations reduce to normal shock relations
	 * applied to the Mach number component normal to the shock: Mn1 = M1 * sin(beta).
	 *
	 * @param m1       upstream Mach number (must be > 1)
	 * @param theta    flow deflection angle in radians
	 * @param gamma    ratio of specific heats
	 * @param wantWeak true for weak shock, false for strong
	 * @return complete shock result
	 */
	public static ObliqueShockResult solve(double m1, double theta, double gamma, boolean wantWeak) {
		double beta = betaFromTheta(m1, theta, gamma, wantWeak);
		return solveFromBeta(m1, beta, theta, gamma, wantWeak);
	}

	/**
	 * Compute all post-shock conditions for a weak oblique shock in air.
	 */
	public static ObliqueShockResult solve(double m1, double theta) {
		return solve(m1, theta, GAMMA_AIR, true);
	}

	/**
	 * Compute post-shock conditions given a known shock angle beta.
	 * Useful when beta is determined by geometry (e.g., cone shock tables).
	 *
	 * @param m1    upstream Mach number
	 * @param beta  shock wave angle in radians
	 * @param gamma ratio of specific heats
	 * @return complete shock result
	 */
	public static ObliqueShockResult solveFromBeta(double m1, double beta, double gamma) {
		double theta = thetaFromBeta(m1, beta, gamma);
		// Determine weak vs strong by comparing against the shock angle at maximum
		// deflection: beta below it is the weak branch, above it the strong one.
		// (Testing beta < PI/2 instead, as this once did, is true for every
		// oblique shock and so reported every solution as weak.)
		double betaMax = betaAtMaxDeflection(m1, gamma);
		boolean isWeak = beta <= betaMax + 1e-8;
		return solveFromBeta(m1, beta, theta, gamma, isWeak);
	}

	private static ObliqueShockResult solveFromBeta(double m1, double beta, double theta,
			double gamma, boolean isWeak) {
		// Normal component of upstream Mach
		double mn1 = m1 * Math.sin(beta);

		// Clamp mn1 to >= 1.0 (numerical safety for near-Mach-wave cases)
		if (mn1 < 1.0) {
			mn1 = 1.0;
		}

		// Apply normal shock relations to the normal Mach component
		double pRatio = NormalShockRelations.pressureRatio(mn1, gamma);
		double tRatio = NormalShockRelations.temperatureRatio(mn1, gamma);
		double rhoRatio = NormalShockRelations.densityRatio(mn1, gamma);
		double p0Ratio = NormalShockRelations.totalPressureRatio(mn1, gamma);

		// Downstream normal Mach component
		double mn2 = NormalShockRelations.downstreamMach(mn1, gamma);

		// Downstream Mach number (tangential component is preserved)
		double m2 = mn2 / Math.sin(beta - theta);

		return new ObliqueShockResult(beta, theta, m1, m2,
				pRatio, tRatio, rhoRatio, p0Ratio, isWeak);
	}

	// ---- Cone shock (Taylor-Maccoll) ----

	/**
	 * Solve for the conical shock angle for a cone in supersonic flow
	 * using the Taylor-Maccoll equation.
	 * <p>
	 * The cone shock angle is always less than the wedge shock angle for the
	 * same deflection angle because the 3D relief effect weakens the shock.
	 * This method uses an iterative shooting approach: guess a shock angle,
	 * integrate the Taylor-Maccoll ODE from the shock to the cone surface,
	 * and iterate until the flow is tangent to the cone.
	 *
	 * @param m1        freestream Mach number (must be > 1)
	 * @param coneAngle cone half-angle in radians
	 * @param gamma     ratio of specific heats
	 * @return shock wave angle in radians
	 * @throws IllegalArgumentException if no attached shock solution exists
	 */
	public static double coneShockAngle(double m1, double coneAngle, double gamma) {
		if (m1 <= 1.0) {
			throw new IllegalArgumentException("Cone shock requires M1 > 1.0, got " + m1);
		}

		// The result depends only on (M1, cone angle, gamma) and each solve costs
		// dozens of Taylor-Maccoll integrations, while the same nose is solved again
		// for every simulation of the same rocket. Detached cases are cached too
		// (as NaN) so blunt noses do not repeat the full bracket scan.
		ConeKey key = new ConeKey(m1, coneAngle, gamma);
		Double cached = CONE_BETA_CACHE.get(key);
		if (cached == null) {
			double beta = solveConeShockAngle(m1, coneAngle, gamma);
			CONE_BETA_CACHE.put(key, beta);
			cached = beta;
		}
		if (Double.isNaN(cached)) {
			throw new IllegalArgumentException(String.format(
					"No attached cone shock for M=%.3f, cone half-angle=%.2f°",
					m1, Math.toDegrees(coneAngle)));
		}
		return cached;
	}

	/**
	 * Uncached cone shock angle solve.
	 *
	 * @return the weak-branch cone shock angle, or NaN if the shock is detached
	 */
	private static double solveConeShockAngle(double m1, double coneAngle, double gamma) {
		// Above the Taylor-Maccoll limit of ~57.5 deg (gamma = 1.4, M -> infinity) no
		// cone carries an attached shock at any Mach number (NACA 1135, Chart 5).
		if (coneAngle >= MAX_ATTACHED_CONE_ANGLE) {
			return Double.NaN;
		}

		double machAngle = Math.asin(1.0 / m1);
		// Shock angle must be greater than both the Mach angle and the cone angle
		double betaLo = Math.max(machAngle, coneAngle) + 1e-6;

		// Fast path: while the 2D wedge of the same angle is attached, the cone shock
		// is weaker than the wedge shock (3D relief), so the weak root lies in
		// [betaLo, betaWedge] and is the only root there.
		// betaFromTheta throws for a detached wedge (theta beyond its maximum deflection), which
		// the cone of a blunt nose is at every Mach node; test it here instead of building the
		// exception
		double betaWedge = Double.NaN;
		if (!(coneAngle > maxDeflectionAngle(m1, gamma) + 1e-8)) {
			try {
				betaWedge = betaFromTheta(m1, coneAngle, gamma, true);
			} catch (IllegalArgumentException e) {
				// Wedge detached; the cone may still be attached, handled by the scan below
			}
		}
		if (betaWedge > betaLo) {
			double rLo = coneShockResidual(m1, betaLo, coneAngle, gamma);
			double rHi = coneShockResidual(m1, betaWedge, coneAngle, gamma);
			if (rLo * rHi < 0) {
				return refineConeRoot(m1, coneAngle, gamma, betaLo, rLo, betaWedge, rHi);
			}
		}

		// General path: the cone weak branch extends beyond the wedge shock angle at
		// maximum deflection (at M=2 the cone detaches at a shock angle of ~69.3 deg,
		// the wedge at 64.7 deg), so the scan must reach pi/2. Scanning only up to the
		// wedge limit falsely reported cones of 39.9-40.7 deg at M=2 as detached.
		double betaHi = Math.PI / 2.0 - 1e-6;
		double scanStep = (betaHi - betaLo) / CONE_SCAN_STEPS;
		double[] betas = new double[CONE_SCAN_STEPS + 1];
		double[] residuals = new double[CONE_SCAN_STEPS + 1];
		int first = -1;
		for (int i = 0; i <= CONE_SCAN_STEPS; i++) {
			betas[i] = betaLo + i * scanStep;
			residuals[i] = coneShockResidual(m1, betas[i], coneAngle, gamma);
			if (Double.isNaN(residuals[i])) {
				continue;
			}
			if (first < 0) {
				first = i;
				continue;
			}
			int prev = i - 1;
			while (prev > first && Double.isNaN(residuals[prev])) {
				prev--;
			}
			if (!Double.isNaN(residuals[prev]) && residuals[prev] * residuals[i] < 0) {
				return refineConeRoot(m1, coneAngle, gamma, betas[prev], residuals[prev], betas[i], residuals[i]);
			}
		}
		if (first < 0) {
			return Double.NaN;
		}

		// No sign change on the grid. Close to detachment the weak and strong roots
		// merge and can fall inside one scan interval, where the residual only shows a
		// local extremum. Find the grid point where the residual comes closest to
		// changing sign and search that neighbourhood for the extremum.
		double sign = Math.signum(residuals[first]);
		int best = -1;
		for (int i = first; i <= CONE_SCAN_STEPS; i++) {
			if (!Double.isNaN(residuals[i]) && (best < 0 || sign * residuals[i] < sign * residuals[best])) {
				best = i;
			}
		}
		double a = betas[Math.max(first, best - 1)];
		double b = betas[Math.min(CONE_SCAN_STEPS, best + 1)];
		double gr = (Math.sqrt(5.0) - 1.0) / 2.0;
		double c = b - gr * (b - a);
		double d = a + gr * (b - a);
		double fc = sign * coneShockResidual(m1, c, coneAngle, gamma);
		double fd = sign * coneShockResidual(m1, d, coneAngle, gamma);
		for (int i = 0; i < 40 && (b - a) > CONE_BETA_TOL; i++) {
			if (fc < 0 || fd < 0) {
				break;
			}
			if (fc < fd || Double.isNaN(fd)) {
				b = d;
				d = c;
				fd = fc;
				c = b - gr * (b - a);
				fc = sign * coneShockResidual(m1, c, coneAngle, gamma);
			} else {
				a = c;
				c = d;
				fc = fd;
				d = a + gr * (b - a);
				fd = sign * coneShockResidual(m1, d, coneAngle, gamma);
			}
		}
		double betaMin = (fc < 0) ? c : (fd < 0 ? d : Double.NaN);
		if (Double.isNaN(betaMin)) {
			return Double.NaN;
		}
		double ra = coneShockResidual(m1, a, coneAngle, gamma);
		return refineConeRoot(m1, coneAngle, gamma, a, ra, betaMin, sign * Math.min(fc, fd));
	}

	/**
	 * Refine a bracketed cone-shock root with the Illinois variant of regula falsi,
	 * falling back to bisection when an evaluation fails.
	 */
	private static double refineConeRoot(double m1, double coneAngle, double gamma,
			double a, double fa, double b, double fb) {
		int side = 0;
		for (int i = 0; i < MAX_ITER; i++) {
			if (Math.abs(b - a) < CONE_BETA_TOL) {
				break;
			}
			double c = (a * fb - b * fa) / (fb - fa);
			if (!(c > Math.min(a, b) && c < Math.max(a, b))) {
				c = 0.5 * (a + b);
			}
			double fc = coneShockResidual(m1, c, coneAngle, gamma);
			if (Double.isNaN(fc)) {
				c = 0.5 * (a + b);
				fc = coneShockResidual(m1, c, coneAngle, gamma);
				if (Double.isNaN(fc)) {
					return c;
				}
			}
			if (fc == 0.0) {
				return c;
			}
			if (fc * fb > 0) {
				b = c;
				fb = fc;
				if (side == -1) {
					fa *= 0.5;
				}
				side = -1;
			} else {
				a = c;
				fa = fc;
				if (side == 1) {
					fb *= 0.5;
				}
				side = 1;
			}
		}
		return 0.5 * (a + b);
	}

	/**
	 * Cone shock angle for air (gamma = 1.4).
	 */
	public static double coneShockAngle(double m1, double coneAngle) {
		return coneShockAngle(m1, coneAngle, GAMMA_AIR);
	}

	/**
	 * Compute post-shock conditions on a cone surface using Taylor-Maccoll theory.
	 * <p>
	 * Returns the surface Mach number, pressure ratio, and temperature ratio
	 * on the cone surface (not immediately behind the shock).
	 *
	 * @param m1        freestream Mach number
	 * @param coneAngle cone half-angle in radians
	 * @param gamma     ratio of specific heats
	 * @return shock result with surface conditions
	 */
	public static ObliqueShockResult solveCone(double m1, double coneAngle, double gamma) {
		double betaCone = coneShockAngle(m1, coneAngle, gamma);
		ConeKey key = new ConeKey(m1, coneAngle, gamma);
		ObliqueShockResult cached = CONE_SURFACE_CACHE.get(key);
		if (cached != null) {
			return cached;
		}
		ObliqueShockResult result = solveConeSurface(m1, coneAngle, gamma, betaCone);
		CONE_SURFACE_CACHE.put(key, result);
		return result;
	}

	private static ObliqueShockResult solveConeSurface(double m1, double coneAngle, double gamma,
			double betaCone) {

		// Post-shock conditions immediately behind the conical shock
		double mn1 = m1 * Math.sin(betaCone);
		if (mn1 < 1.0) mn1 = 1.0;

		// Integrate Taylor-Maccoll ODE to find surface conditions
		double[] surfaceState = taylorMaccollIntegrate(m1, betaCone, coneAngle, gamma);
		double vSurface = surfaceState[0]; // V/Vmax on cone surface
		double mSurface = vToMach(vSurface, gamma);

		// Surface conditions via total pressure path (isentropic from post-shock to surface).
		// Uses freestream total pressure → shock loss → isentropic expansion to surface Mach.
		// This avoids the numerically sensitive intermediate M2 computation.
		double gm1 = gamma - 1.0;
		double gm1h = gm1 / 2.0;
		double p0Ratio = NormalShockRelations.totalPressureRatio(mn1, gamma);
		double p01_over_p1 = Math.pow(1.0 + gm1h * m1 * m1, gamma / gm1);
		double p0s_over_ps = Math.pow(1.0 + gm1h * mSurface * mSurface, gamma / gm1);
		double pRatioSurface = p0Ratio * p01_over_p1 / p0s_over_ps;

		double t01_over_t1 = 1.0 + gm1h * m1 * m1;
		double t0s_over_ts = 1.0 + gm1h * mSurface * mSurface;
		double tRatioSurface = t01_over_t1 / t0s_over_ts;
		double rhoRatioSurface = pRatioSurface / tRatioSurface;

		return new ObliqueShockResult(betaCone, coneAngle, m1, mSurface,
				pRatioSurface, tRatioSurface, rhoRatioSurface, p0Ratio, true);
	}

	/**
	 * Compute cone surface conditions for air (gamma = 1.4).
	 */
	public static ObliqueShockResult solveCone(double m1, double coneAngle) {
		return solveCone(m1, coneAngle, GAMMA_AIR);
	}

	/**
	 * Compute the pressure coefficient on a cone surface.
	 * Cp = 2/(gamma*M1^2) * (p_surface/p1 - 1)
	 *
	 * @param m1        freestream Mach number
	 * @param coneAngle cone half-angle in radians
	 * @param gamma     ratio of specific heats
	 * @return pressure coefficient Cp
	 */
	public static double conePressureCoefficient(double m1, double coneAngle, double gamma) {
		ObliqueShockResult result = solveCone(m1, coneAngle, gamma);
		return 2.0 / (gamma * m1 * m1) * (result.pressureRatio - 1.0);
	}

	/**
	 * Cone pressure coefficient for air (gamma = 1.4).
	 */
	public static double conePressureCoefficient(double m1, double coneAngle) {
		return conePressureCoefficient(m1, coneAngle, GAMMA_AIR);
	}

	// ---- Taylor-Maccoll ODE integration ----

	/**
	 * Residual function for the cone shock angle root search.
	 * Integrates Taylor-Maccoll from shock angle to cone angle;
	 * residual = tangential velocity Vθ at the cone surface (should be zero).
	 */
	private static double coneShockResidual(double m1, double beta, double coneAngle, double gamma) {
		try {
			double[] state = taylorMaccollIntegrate(m1, beta, coneAngle, gamma);
			if (!Double.isNaN(state[2])) {
				// Vθ vanished at θ_zero > coneAngle: positive, and tends to zero
				// continuously as beta approaches the root from above
				return state[2] - coneAngle;
			}
			return state[1]; // Vθ at cone surface — should be zero for correct beta
		} catch (Exception e) {
			return Double.NaN;
		}
	}

	/**
	 * Integrate the Taylor-Maccoll ODE from the shock to the cone surface.
	 * <p>
	 * The Taylor-Maccoll equation in non-dimensional form (V normalized by Vmax):
	 * <pre>
	 *   dVr/dθ = Vθ
	 *   dVθ/dθ = [ Vr * Vθ^2 - (γ-1)/2 * (1 - Vr^2 - Vθ^2) * (2*Vr + Vθ*cot(θ)) ]
	 *            / [ (γ-1)/2 * (1 - Vr^2 - Vθ^2) - Vθ^2 ]
	 * </pre>
	 * <p>
	 * Integration proceeds from θ = beta (shock) toward θ = coneAngle (surface).
	 * At the cone surface, Vθ (the radial component perpendicular to the ray
	 * from the apex) should be zero.
	 *
	 * @return {V_total, Vθ_at_surface, θ_zero}: Vθ is the component to check for zero;
	 *         θ_zero is the ray angle at which Vθ reached zero before the cone surface
	 *         (the shock is then too strong), or NaN if it did not
	 */
	private static double[] taylorMaccollIntegrate(double m1, double beta, double coneAngle,
			double gamma) {
		double gm1h = (gamma - 1.0) / 2.0; // (gamma-1)/2

		// Post-shock conditions at the shock surface
		double mn1 = m1 * Math.sin(beta);
		if (mn1 < 1.0) mn1 = 1.0;

		double mn2 = NormalShockRelations.downstreamMach(mn1, gamma);
		// Deflection angle at the shock for the oblique shock
		double thetaShock = thetaFromBeta(m1, beta, gamma);

		// Post-shock Mach number
		double m2 = mn2 / Math.sin(beta - thetaShock);

		// Non-dimensional velocity V/Vmax
		double vOverVmax = machToV(m2, gamma);

		// Decompose post-shock velocity into conical coordinates at angle theta=beta.
		// Flow direction is at angle thetaShock from axis; ray is at angle beta.
		// Angle between flow and ray = beta - thetaShock.
		// Vtheta negative: flow directed toward axis (decreasing theta).
		TaylorMaccollStepper tm = new TaylorMaccollStepper(gm1h);
		double vr = vOverVmax * Math.cos(beta - thetaShock);
		double vtheta = -vOverVmax * Math.sin(beta - thetaShock);

		// Adaptive RK4 integration from theta=beta down to theta=coneAngle.
		// Uses step doubling with Richardson extrapolation for error control.
		double theta = beta;
		double h = (coneAngle - beta) / 200.0;
		int maxSteps = 50000;

		// Slope dVθ/dθ at the current state, shared by the full and first half step and kept
		// across rejected iterations (valid while the state is unchanged)
		double k1t = 0;
		boolean k1Valid = false;

		for (int step = 0; step < maxSteps; step++) {
			double remaining = coneAngle - theta;
			if (Math.abs(remaining) < 1e-14) break;
			if (Math.abs(h) > Math.abs(remaining)) h = remaining;

			if (!k1Valid) {
				k1t = tm.dVthetaDtheta(theta, vr, vtheta);
				k1Valid = true;
			}
			tm.step(theta, vr, vtheta, k1t, h);
			double fullVr = tm.outVr;
			double fullVt = tm.outVt;
			double hh = h * 0.5;
			tm.step(theta, vr, vtheta, k1t, hh);
			tm.step(theta + hh, tm.outVr, tm.outVt, hh);
			double halfVr = tm.outVr;
			double halfVt = tm.outVt;

			double errVr = Math.abs(halfVr - fullVr) / 15.0;
			double errVt = Math.abs(halfVt - fullVt) / 15.0;
			double scale = Math.max(1e-10, Math.sqrt(vr * vr + vtheta * vtheta));
			double err = Math.max(errVr, errVt) / scale;

			if (Double.isNaN(err) || Double.isInfinite(err)) {
				h *= 0.1;
				if (Math.abs(h) < 1e-15) break;
				continue;
			}

			double factor = 0.9 * Math.pow(TM_TOL / Math.max(err, 1e-30), 0.2);
			factor = Math.max(0.1, Math.min(factor, 5.0));

			if (err <= TM_TOL || Math.abs(h) < 1e-15) {
				double newVr = halfVr + (halfVr - fullVr) / 15.0;
				double newVt = halfVt + (halfVt - fullVt) / 15.0;
				if (newVt >= 0 && vtheta < 0 && Math.abs(coneAngle - (theta + h)) > 1e-14) {
					// The flow became tangent to a ray before reaching the cone: this
					// shock is too strong for the cone. Report where that happened
					// instead of integrating on into the singular region beyond it.
					double thetaZero = theta + h * (-vtheta) / (newVt - vtheta);
					return new double[] { Math.sqrt(newVr * newVr + newVt * newVt), newVt, thetaZero };
				}
				vr = newVr;
				vtheta = newVt;
				theta += h;
				k1Valid = false;
			}

			h *= factor;
		}

		double vTotal = Math.sqrt(vr * vr + vtheta * vtheta);
		return new double[] { vTotal, vtheta, Double.NaN };
	}

	/**
	 * Classical RK4 stepper for the Taylor-Maccoll system, working on primitive
	 * state so that the many thousands of right-hand-side evaluations of one cone
	 * solve do not allocate.
	 * <p>
	 * State variables: Vr (radial velocity / Vmax), Vθ (tangential / Vmax)
	 * The ODE is:
	 *   dVr/dθ = Vθ
	 *   dVθ/dθ = [Vr*Vθ² - gm1h*(1 - Vr² - Vθ²)*(2*Vr + Vθ*cot(θ))] / [gm1h*(1 - Vr² - Vθ²) - Vθ²]
	 */
	private static final class TaylorMaccollStepper {
		private final double gm1h;
		/** Result of the last {@link #step} call. */
		double outVr;
		double outVt;

		TaylorMaccollStepper(double gm1h) {
			this.gm1h = gm1h;
		}

		void step(double theta, double vr, double vt, double h) {
			step(theta, vr, vt, dVthetaDtheta(theta, vr, vt), h);
		}

		/**
		 * One RK4 step whose first slope k1t = dVθ/dθ(theta, vr, vt) the caller already has:
		 * the full step and the first half step of a step-doubling iteration start from the
		 * same state, and a rejected iteration retries from it.
		 */
		void step(double theta, double vr, double vt, double k1t, double h) {
			double hh = 0.5 * h;
			double k1r = vt;
			double v2r = vr + hh * k1r;
			double v2t = vt + hh * k1t;
			double k2r = v2t;
			double k2t = dVthetaDtheta(theta + hh, v2r, v2t);
			double v3r = vr + hh * k2r;
			double v3t = vt + hh * k2t;
			double k3r = v3t;
			double k3t = dVthetaDtheta(theta + hh, v3r, v3t);
			double v4r = vr + h * k3r;
			double v4t = vt + h * k3t;
			double k4r = v4t;
			double k4t = dVthetaDtheta(theta + h, v4r, v4t);
			outVr = vr + h / 6.0 * (k1r + 2.0 * k2r + 2.0 * k3r + k4r);
			outVt = vt + h / 6.0 * (k1t + 2.0 * k2t + 2.0 * k3t + k4t);
		}

		/**
		 * Recently evaluated cot(theta), keyed by the exact bits of theta. Of the twelve
		 * right-hand-side evaluations of one step-doubling iteration (a full step and two
		 * half steps) only five are at new ray angles: k2 and k3 of a step share their angle,
		 * the full step's midpoint is the first half step's end and the second's start, and
		 * the full step's end is the next iteration's start. Four entries cover all reuse.
		 */
		private final long[] cotKeys = new long[4];
		private final double[] cotValues = new double[4];
		private int cotCount;
		private int cotNext;

		/** cos(theta) / sin(theta), reusing the value of an identical earlier theta. */
		private double cot(double theta) {
			long bits = Double.doubleToRawLongBits(theta);
			for (int i = 0; i < cotCount; i++) {
				if (cotKeys[i] == bits) {
					return cotValues[i];
				}
			}
			double cot = Math.cos(theta) / Math.sin(theta);
			cotKeys[cotNext] = bits;
			cotValues[cotNext] = cot;
			cotNext = (cotNext + 1) & 3;
			if (cotCount < 4) {
				cotCount++;
			}
			return cot;
		}

		private double dVthetaDtheta(double theta, double vr, double vtheta) {
			double vsq = vr * vr + vtheta * vtheta;
			double residualTerm = 1.0 - vsq; // (Vmax² - V²)/Vmax²
			double cotTheta = cot(theta);

			double numerator = vr * vtheta * vtheta - gm1h * residualTerm * (2.0 * vr + vtheta * cotTheta);
			double denominator = gm1h * residualTerm - vtheta * vtheta;

			if (Math.abs(denominator) < 1e-15) {
				// Near-singular — flow approaching sonic in the theta direction.
				// Return a large value with the correct sign to signal the integration to stop,
				// rather than returning 0.0 which incorrectly implies smooth behavior.
				return Math.copySign(1e10, -vtheta);
			}
			return numerator / denominator;
		}
	}

	// ---- Velocity-Mach conversion for Taylor-Maccoll ----

	/**
	 * Convert Mach number to non-dimensional velocity V/Vmax.
	 * Vmax = sqrt(2*cp*T0) is the maximum possible velocity (complete expansion to T=0).
	 * V/Vmax = sqrt(M² / (M² + 2/(gamma-1)))
	 */
	private static double machToV(double mach, double gamma) {
		double gm1 = gamma - 1.0;
		double m2 = mach * mach;
		return Math.sqrt(m2 / (m2 + 2.0 / gm1));
	}

	/**
	 * Convert non-dimensional velocity V/Vmax back to Mach number.
	 */
	private static double vToMach(double vOverVmax, double gamma) {
		double gm1 = gamma - 1.0;
		double v2 = vOverVmax * vOverVmax;
		if (v2 >= 1.0) {
			// V/Vmax = 1.0 corresponds to complete expansion to zero temperature,
			// i.e., infinite Mach. Return a very large finite value to avoid
			// Infinity/NaN propagation in downstream calculations.
			return Double.MAX_VALUE / 2;
		}
		return Math.sqrt(2.0 / gm1 * v2 / (1.0 - v2));
	}
}
