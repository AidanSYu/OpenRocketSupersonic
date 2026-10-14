package info.openrocket.core.campaign;

import java.util.LinkedHashMap;
import java.util.Map;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.logging.Warning;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.masscalc.MassCalculator;
import info.openrocket.core.rocketcomponent.ComponentAssembly;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.util.CoordinateIF;

/**
 * One aerodynamic evaluation point: total coefficients exactly as the simulation sees them
 * (BarrowmanCalculator.getAerodynamicForces) plus whether the output sanitiser had to clamp
 * a non-finite / out-of-range value.
 */
public final class AeroProbe {

	public static final class Sample {
		public double mach, aoa, theta;
		public double cd, cn, cna, xcp, cm, cmq, cside, croll;
		public boolean clamped;
		public boolean threw;
		public Throwable cause;
		public String error;

		public boolean finite() {
			return Double.isFinite(cd) && Double.isFinite(cn) && Double.isFinite(cna) && Double.isFinite(cm)
					&& Double.isFinite(cmq) && Double.isFinite(cside) && Double.isFinite(croll);
		}

		/** Bitwise equality of every recorded coefficient. */
		public boolean sameAs(Sample o) {
			return Double.compare(cd, o.cd) == 0 && Double.compare(cn, o.cn) == 0 && Double.compare(cna, o.cna) == 0
					&& Double.compare(xcp, o.xcp) == 0 && Double.compare(cm, o.cm) == 0
					&& Double.compare(cmq, o.cmq) == 0 && Double.compare(cside, o.cside) == 0
					&& Double.compare(croll, o.croll) == 0;
		}

		@Override
		public String toString() {
			return Campaign.fmt("M=%.4f a=%.2fdeg th=%.1fdeg CD=%.6g CN=%.6g CNa=%.6g xCP=%.6g Cm=%.6g Cmq=%.6g "
					+ "Cside=%.4g Croll=%.4g clamped=%b%s", mach, Math.toDegrees(aoa), Math.toDegrees(theta), cd, cn,
					cna, xcp, cm, cmq, cside, croll, clamped, threw ? " THREW " + error : "");
		}
	}

	private final FlightConfiguration config;
	private final BarrowmanCalculator calc;
	private final CoordinateIF cg;

	public AeroProbe(FlightConfiguration config) {
		this(config, new BarrowmanCalculator());
	}

	public AeroProbe(FlightConfiguration config, BarrowmanCalculator calc) {
		this.config = config;
		this.calc = calc;
		this.cg = MassCalculator.calculateLaunch(config).getCM();
	}

	public CoordinateIF cg() {
		return cg;
	}

	public FlightConditions conditions(double mach, double aoa, double theta) {
		FlightConditions c = new FlightConditions(config);
		c.setMach(mach);
		c.setAOA(aoa);
		c.setTheta(theta);
		c.setPitchCenter(cg);
		return c;
	}

	public Sample eval(double mach, double aoa, double theta) {
		Sample s = new Sample();
		s.mach = mach;
		s.aoa = aoa;
		s.theta = theta;
		try {
			FlightConditions c = conditions(mach, aoa, theta);
			WarningSet w = new WarningSet();
			AerodynamicForces f = calc.getAerodynamicForces(config, c, w);
			s.cd = f.getCD();
			s.cn = f.getCN();
			s.cna = f.getCP().getWeight();
			s.xcp = f.getCP().getX();
			s.cm = f.getCm();
			s.cmq = f.getCmq();
			s.cside = f.getCside();
			s.croll = f.getCroll();
			s.clamped = w.contains(Warning.FORCE_COEFFICIENT_CLAMPED);
		} catch (Throwable t) {
			s.threw = true;
			s.cause = t;
			s.error = t.getClass().getSimpleName() + ": " + t.getMessage();
			s.cd = s.cn = s.cna = s.xcp = s.cm = s.cmq = s.cside = s.croll = Double.NaN;
		}
		return s;
	}

	/**
	 * Per-component breakdown at a point (non-assembly components only), keyed by
	 * "ClassName:name". Each value is {CD, pressureCD, baseCD, frictionCD, CNa, xCP*CNa, Cmq}.
	 * Raw values are taken before the per-component NaN zeroing is visible to callers, by
	 * recording NaN flags first.
	 */
	public Map<String, double[]> breakdown(double mach, double aoa, double theta) {
		Map<String, double[]> out = new LinkedHashMap<>();
		FlightConditions c = conditions(mach, aoa, theta);
		Map<RocketComponent, AerodynamicForces> m = new BarrowmanCalculator().getForceAnalysis(config, c,
				new WarningSet());
		for (Map.Entry<RocketComponent, AerodynamicForces> e : m.entrySet()) {
			if (e.getKey() instanceof ComponentAssembly) {
				continue;
			}
			AerodynamicForces f = e.getValue();
			String key = e.getKey().getClass().getSimpleName() + ":" + e.getKey().getName();
			double[] prev = out.get(key);
			double[] v = new double[] { f.getCD(), f.getPressureCD(), f.getBaseCD(), f.getFrictionCD(),
					f.getCP().getWeight(), f.getCP().getWeight() * f.getCP().getX(), f.getCmq() };
			if (prev != null) {
				for (int i = 0; i < v.length; i++) {
					v[i] += prev[i];
				}
			}
			out.put(key, v);
		}
		return out;
	}
}
