package info.openrocket.core.simulation;

import java.util.Arrays;

import info.openrocket.core.aerodynamics.BarrowmanDragCalculator;
import info.openrocket.core.material.Material;
import info.openrocket.core.models.atmosphere.AtmosphericConditions;
import info.openrocket.core.rocketcomponent.ExternalComponent;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.SymmetricComponent;
import info.openrocket.core.util.MathUtil;

/**
 * Transient temperature of the airframe skin under aerodynamic heating, for the wall temperature
 * of the supersonic skin-friction model.
 * <p>
 * A rocket leaves the pad with its skin at the air temperature and reaches supersonic speed
 * within seconds, while the recovery temperature of the boundary layer rises to
 * T_aw = T_e (1 + r (gamma-1)/2 M^2): about 2.6 T_e at Mach 3. The skin lags behind it, so for
 * much of the supersonic flight the wall is cold relative to the recovery temperature and the
 * skin friction is higher than the adiabatic-wall value (Van Driest II with T_w/T_e;
 * Sommer &amp; Short, NACA TN 3391; Loposer &amp; Rumsey, NACA RM L54G14). The lag is set by heat
 * conduction into the skin, computed here.
 * <p>
 * Model: one-dimensional conduction through a slab of the skin's thickness (implicit Euler,
 * {@value #NODES} nodes, insulated inner face), heated at the outer face by
 * q = h (T_aw - T_w) - eps sigma (T_w^4 - T_e^4). The heat-transfer coefficient comes from the
 * Reynolds analogy in Colburn's form, St = (C_F / 2) Pr^(-2/3), with C_F the length-averaged
 * Van Driest II skin friction of the body at the current wall temperature, so h = St rho V c_p
 * (Kays &amp; Crawford, "Convective Heat and Mass Transfer", Ch. 13). The recovery factor is the
 * Van Driest II value r = 0.88 (Pr^(1/3) for turbulent flow). One slab stands for the whole
 * airframe: the symmetric component with the largest wetted area sets the thickness and the
 * material class.
 * <p>
 * Material classes (thermal properties at room temperature): a skin of density at least
 * {@value #METAL_DENSITY} kg/m^3 is taken as aluminium alloy (Incropera &amp; DeWitt,
 * "Fundamentals of Heat and Mass Transfer", Table A.1, 2024-T6: k = 177 W/m K, c = 875 J/kg K);
 * any other skin as a glass-fibre/epoxy laminate across its thickness (k = 0.35 W/m K,
 * c = 1100 J/kg K, rho = 1850 kg/m^3: representative through-thickness values of E-glass/epoxy,
 * whose published conductivities lie between about 0.3 and 0.4 W/m K), the usual airframe of a
 * supersonic amateur rocket. This class is an assumption for skins of unknown construction: a
 * carbon laminate conducts somewhat better, and paper or phenolic tubes, of lower thermal
 * effusivity sqrt(k rho c), heat faster. A RASAero import carries no material or wall
 * thickness (the importer sets 2 mm), so its airframe is the laminate class at 2 mm.
 */
public final class SkinTemperatureModel {

	/** Nodes across the skin thickness. */
	static final int NODES = 16;
	/** Density from which a skin is taken as metal (kg/m^3). */
	static final double METAL_DENSITY = 2400;

	/** Aluminium alloy 2024-T6, Incropera &amp; DeWitt Table A.1. */
	static final double METAL_CONDUCTIVITY = 177;
	static final double METAL_SPECIFIC_HEAT = 875;

	/** E-glass/epoxy laminate, representative through-thickness values. */
	static final double LAMINATE_CONDUCTIVITY = 0.35;
	static final double LAMINATE_SPECIFIC_HEAT = 1100;
	static final double LAMINATE_DENSITY = 1850;

	/** Thickness bounds for the slab (m). */
	static final double MIN_THICKNESS = 0.0005;
	static final double MAX_THICKNESS = 0.010;

	/** Total emissivity of a painted surface. */
	static final double EMISSIVITY = 0.9;
	static final double STEFAN_BOLTZMANN = 5.670374419e-8;
	/** Prandtl number of air and specific heat at constant pressure. */
	static final double PRANDTL = 0.71;
	static final double CP_AIR = 1004.5;
	/** Turbulent recovery factor, the Van Driest II value. */
	static final double RECOVERY_FACTOR = 0.88;

	private final double conductivity;
	private final double density;
	private final double specificHeat;
	private final double thickness;
	private final double[] temperature = new double[NODES];

	// work arrays of the tridiagonal solve
	private final double[] lower = new double[NODES];
	private final double[] diag = new double[NODES];
	private final double[] upper = new double[NODES];
	private final double[] rhs = new double[NODES];

	SkinTemperatureModel(double conductivity, double density, double specificHeat, double thickness,
			double initialTemperature) {
		this.conductivity = conductivity;
		this.density = density;
		this.specificHeat = specificHeat;
		this.thickness = MathUtil.clamp(thickness, MIN_THICKNESS, MAX_THICKNESS);
		Arrays.fill(temperature, initialTemperature);
	}

	private SkinTemperatureModel(SkinTemperatureModel orig) {
		this.conductivity = orig.conductivity;
		this.density = orig.density;
		this.specificHeat = orig.specificHeat;
		this.thickness = orig.thickness;
		System.arraycopy(orig.temperature, 0, this.temperature, 0, NODES);
	}

	/**
	 * Skin of the given configuration at a uniform initial temperature.
	 *
	 * @param configuration      the flight configuration
	 * @param initialTemperature skin temperature at launch (K)
	 * @return the skin model
	 */
	public static SkinTemperatureModel forConfiguration(FlightConfiguration configuration, double initialTemperature) {
		SymmetricComponent skin = null;
		double maxWet = -1;
		for (RocketComponent c : configuration.getActiveComponents()) {
			if (c instanceof SymmetricComponent s) {
				double wet = s.getComponentWetArea();
				if (wet > maxWet) {
					maxWet = wet;
					skin = s;
				}
			}
		}
		double thickness = skin != null ? skin.getThickness() : 0.002;
		Material material = skin != null ? ((ExternalComponent) skin).getMaterial() : null;
		if (material != null && material.getDensity() >= METAL_DENSITY) {
			return new SkinTemperatureModel(METAL_CONDUCTIVITY, material.getDensity(), METAL_SPECIFIC_HEAT, thickness,
					initialTemperature);
		}
		return new SkinTemperatureModel(LAMINATE_CONDUCTIVITY, LAMINATE_DENSITY, LAMINATE_SPECIFIC_HEAT, thickness,
				initialTemperature);
	}

	/** @return an independent copy (for a separated stage) */
	public SkinTemperatureModel copy() {
		return new SkinTemperatureModel(this);
	}

	/** @return the outer-surface temperature (K) */
	public double getSurfaceTemperature() {
		return temperature[0];
	}

	/** @return the slab thickness (m) */
	double getThickness() {
		return thickness;
	}

	/**
	 * Heat-transfer coefficient h = St rho V c_p of the turbulent boundary layer, with
	 * St = (C_F / 2) Pr^(-2/3) and C_F the Van Driest II average over the body length.
	 *
	 * @param mach        Mach number
	 * @param velocity    airspeed (m/s)
	 * @param atmosphere  free-stream conditions
	 * @param length      body length (m)
	 * @param wall        wall temperature (K)
	 * @return h (W/m^2 K)
	 */
	static double heatTransferCoefficient(double mach, double velocity, AtmosphericConditions atmosphere,
			double length, double wall) {
		double nu = atmosphere.getKinematicViscosity();
		if (!(velocity > 0) || !(length > 0) || !(nu > 0)) {
			return 0;
		}
		double re = velocity * length / nu;
		if (re < 1e4) {
			return 0;
		}
		double cf = BarrowmanDragCalculator.vanDriestIICf(Math.max(mach, 0.01), re, atmosphere.getTemperature(), wall);
		double stanton = 0.5 * cf * Math.pow(PRANDTL, -2.0 / 3.0);
		return stanton * atmosphere.getDensity() * velocity * CP_AIR;
	}

	/**
	 * Advance the skin temperature over a time step at the given flight state.
	 *
	 * @param dt         time step (s)
	 * @param mach       Mach number
	 * @param velocity   airspeed (m/s)
	 * @param atmosphere free-stream conditions
	 * @param length     body length (m)
	 */
	public void advance(double dt, double mach, double velocity, AtmosphericConditions atmosphere, double length) {
		if (!(dt > 0) || atmosphere == null) {
			return;
		}
		double te = atmosphere.getTemperature();
		double taw = te * (1.0 + RECOVERY_FACTOR * (AtmosphericConditions.GAMMA - 1.0) / 2.0 * mach * mach);
		double tw = temperature[0];
		double h = heatTransferCoefficient(mach, velocity, atmosphere, length, tw);
		// Radiation linearised about the current surface temperature: eps sigma (Tw^4 - Te^4)
		// = hr (Tw - Te) with hr = eps sigma (Tw^2 + Te^2)(Tw + Te).
		double hr = EMISSIVITY * STEFAN_BOLTZMANN * (tw * tw + te * te) * (tw + te);

		conduct(dt, h + hr, h * taw + hr * te);
	}

	/**
	 * Advance with a fixed heat-transfer coefficient and recovery temperature and no radiation
	 * (for verification against the analytic conduction solutions).
	 */
	void advanceFixed(double dt, double h, double recoveryTemperature) {
		if (dt > 0) {
			conduct(dt, h, h * recoveryTemperature);
		}
	}

	/**
	 * One implicit-Euler step of the conduction through the slab with the surface flux
	 * q = flux - hTotal T_w (inner face insulated), solved by the Thomas algorithm.
	 */
	private void conduct(double dt, double hTotal, double flux) {
		double dx = thickness / (NODES - 1);
		double g = conductivity / dx;
		for (int i = 0; i < NODES; i++) {
			double cap = density * specificHeat * dx * ((i == 0 || i == NODES - 1) ? 0.5 : 1.0) / dt;
			lower[i] = i > 0 ? -g : 0;
			upper[i] = i < NODES - 1 ? -g : 0;
			diag[i] = cap + (i > 0 ? g : 0) + (i < NODES - 1 ? g : 0);
			rhs[i] = cap * temperature[i];
		}
		diag[0] += hTotal;
		rhs[0] += flux;
		for (int i = 1; i < NODES; i++) {
			double m = lower[i] / diag[i - 1];
			diag[i] -= m * upper[i - 1];
			rhs[i] -= m * rhs[i - 1];
		}
		temperature[NODES - 1] = rhs[NODES - 1] / diag[NODES - 1];
		for (int i = NODES - 2; i >= 0; i--) {
			temperature[i] = (rhs[i] - upper[i] * temperature[i + 1]) / diag[i];
		}
	}
}
