package info.openrocket.core.simulation;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import info.openrocket.core.aerodynamics.BarrowmanDragCalculator;
import info.openrocket.core.material.Material;
import info.openrocket.core.material.MaterialGroup;
import info.openrocket.core.models.atmosphere.AtmosphericConditions;
import info.openrocket.core.rocketcomponent.ExternalComponent;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.SymmetricComponent;
import info.openrocket.core.util.MathUtil;
import info.openrocket.core.util.ModID;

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
 * Model: every body component (nose, tubes, transitions) is a slab of its wall thickness
 * (one-dimensional conduction, implicit Euler, {@value #NODES} nodes, insulated inner face),
 * heated at the outer face by q = h (T_aw - T_w) - eps sigma (T_w^4 - T_e^4). The heat-transfer
 * coefficient comes from the Reynolds analogy in Colburn's form, St = (C_F / 2) Pr^(-2/3), with
 * C_F the length-averaged Van Driest II skin friction of the body at the current wall
 * temperature, so h = St rho V c_p (Kays &amp; Crawford, "Convective Heat and Mass Transfer",
 * Ch. 13). The recovery factor is the Van Driest II value r = 0.88 (Pr^(1/3) for turbulent flow).
 * The wall temperature seen by the friction model is the wetted-area mean over the active body
 * components, so a sustainer leaves its booster's skin behind at separation. Fins take that same
 * wall temperature.
 * <p>
 * Thermal properties at room temperature, chosen by the component's material: aluminium alloy
 * (2024-T6: k = 177 W/m K, c = 875 J/kg K), magnesium (k = 156, c = 1024), plain carbon steel
 * (k = 60.5, c = 434), stainless steel and nickel alloys (AISI 304: k = 14.9, c = 477), titanium
 * (k = 21.9, c = 522) and brass (k = 110, c = 380), all from Incropera &amp; DeWitt,
 * "Fundamentals of Heat and Mass Transfer", Table A.1, with the material's own density; an
 * unnamed metal is taken as aluminium. Any other material is taken as a glass-fibre/epoxy laminate
 * across its thickness (k = 0.35 W/m K, c = 1100 J/kg K, rho = 1850 kg/m^3: representative
 * through-thickness values of E-glass/epoxy, whose published conductivities lie between about 0.3
 * and 0.4 W/m K), the usual airframe of a supersonic amateur rocket. That class is an assumption
 * for skins of unknown construction: a carbon laminate conducts somewhat better, and paper or
 * phenolic tubes, of lower thermal effusivity sqrt(k rho c), heat faster. A RASAero import carries
 * no material or wall thickness (the importer sets 2 mm), so its airframe is the laminate class at
 * 2 mm.
 */
public final class SkinTemperatureModel {

	/** Nodes across the skin thickness. */
	static final int NODES = 16;

	/** E-glass/epoxy laminate, representative through-thickness values. */
	static final double LAMINATE_CONDUCTIVITY = 0.35;
	static final double LAMINATE_SPECIFIC_HEAT = 1100;
	static final double LAMINATE_DENSITY = 1850;
	/** Aluminium alloy 2024-T6, Incropera &amp; DeWitt Table A.1. */
	static final double ALUMINIUM_CONDUCTIVITY = 177;
	static final double ALUMINIUM_SPECIFIC_HEAT = 875;

	/** Thickness bounds for a slab (m). */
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

	/** Slabs of the body components, in the configuration's component order. */
	private final Map<RocketComponent, Slab> slabs = new LinkedHashMap<>();

	/*
	 * The modelled slabs among the active components of a configuration, in its component
	 * order, with their wetted areas: getActiveComponents walks the component tree, and both
	 * the surface temperature (every aerodynamic evaluation) and the step advance need them.
	 * They depend on the tree, the component geometry and the active stages only, so they are
	 * rebuilt when the configuration, its modID, the rocket's modID or the active-stage mask
	 * changes.
	 */
	private FlightConfiguration activeConfig = null;
	private ModID activeConfigModID = null;
	private ModID activeRocketModID = null;
	private long activeStageMask = 0;
	private Slab[] activeSlabs = null;
	private double[] activeWetAreas = null;

	private SkinTemperatureModel() {
	}

	/**
	 * Skin of every body component of the configuration at a uniform initial temperature.
	 *
	 * @param configuration      the flight configuration at launch (all stages)
	 * @param initialTemperature skin temperature at launch (K)
	 * @return the skin model
	 */
	public static SkinTemperatureModel forConfiguration(FlightConfiguration configuration, double initialTemperature) {
		SkinTemperatureModel model = new SkinTemperatureModel();
		for (RocketComponent c : configuration.getActiveComponents()) {
			if (c instanceof SymmetricComponent s && s.getComponentWetArea() > 0) {
				model.slabs.put(c, Slab.forComponent(s, initialTemperature));
			}
		}
		return model;
	}

	/** @return an independent copy (for a separated stage) */
	public SkinTemperatureModel copy() {
		SkinTemperatureModel copy = new SkinTemperatureModel();
		for (Map.Entry<RocketComponent, Slab> e : slabs.entrySet()) {
			copy.slabs.put(e.getKey(), e.getValue().copy());
		}
		return copy;
	}

	/**
	 * @param configuration the current configuration
	 * @return the wetted-area mean outer-surface temperature of its body components (K), or NaN if
	 * 	none is modelled
	 */
	public double getSurfaceTemperature(FlightConfiguration configuration) {
		updateActive(configuration);
		Slab[] active = activeSlabs;
		double[] wetAreas = activeWetAreas;
		double sum = 0;
		double area = 0;
		for (int i = 0; i < active.length; i++) {
			double wet = wetAreas[i];
			sum += wet * active[i].getSurfaceTemperature();
			area += wet;
		}
		return area > 0 ? sum / area : Double.NaN;
	}

	/** Rebuild the active slabs and their wetted areas when the configuration changed. */
	private void updateActive(FlightConfiguration configuration) {
		long stageMask = 0;
		int stages = configuration.getRocket().getStageCount();
		for (int i = 0; i < stages; i++) {
			if (configuration.isStageActive(i)) {
				stageMask |= 1L << (i & 63);
			}
		}
		ModID configModID = configuration.getModID();
		ModID rocketModID = configuration.getRocket().getModID();
		if (activeSlabs != null && activeConfig == configuration && activeConfigModID == configModID
				&& activeRocketModID == rocketModID && activeStageMask == stageMask) {
			return;
		}
		List<Slab> active = new ArrayList<>();
		List<Double> wetAreas = new ArrayList<>();
		for (RocketComponent c : configuration.getActiveComponents()) {
			Slab slab = slabs.get(c);
			if (slab != null) {
				active.add(slab);
				wetAreas.add(((SymmetricComponent) c).getComponentWetArea());
			}
		}
		activeSlabs = active.toArray(new Slab[0]);
		activeWetAreas = new double[wetAreas.size()];
		for (int i = 0; i < activeWetAreas.length; i++) {
			activeWetAreas[i] = wetAreas.get(i);
		}
		activeConfig = configuration;
		activeConfigModID = configModID;
		activeRocketModID = rocketModID;
		activeStageMask = stageMask;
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
	 * Advance the skin temperatures of the active body components over a time step.
	 *
	 * @param dt            time step (s)
	 * @param mach          Mach number
	 * @param velocity      airspeed (m/s)
	 * @param atmosphere    free-stream conditions
	 * @param configuration the current configuration
	 */
	public void advance(double dt, double mach, double velocity, AtmosphericConditions atmosphere,
			FlightConfiguration configuration) {
		if (!(dt > 0) || atmosphere == null) {
			return;
		}
		double wall = getSurfaceTemperature(configuration);
		if (Double.isNaN(wall)) {
			return;
		}
		double te = atmosphere.getTemperature();
		double taw = te * (1.0 + RECOVERY_FACTOR * (AtmosphericConditions.GAMMA - 1.0) / 2.0 * mach * mach);
		double h = heatTransferCoefficient(mach, velocity, atmosphere, configuration.getLengthAerodynamic(), wall);
		// getSurfaceTemperature above has brought the active slabs up to date
		for (Slab slab : activeSlabs) {
			slab.advance(dt, h, taw, te);
		}
	}

	/** One-dimensional conducting slab with a convective and radiating outer face. */
	static final class Slab {
		private final double conductivity;
		private final double density;
		private final double specificHeat;
		private final double thickness;
		private final double[] temperature = new double[NODES];
		private final double[] diag = new double[NODES];
		private final double[] rhs = new double[NODES];

		Slab(double conductivity, double density, double specificHeat, double thickness, double initialTemperature) {
			this.conductivity = conductivity;
			this.density = density;
			this.specificHeat = specificHeat;
			this.thickness = MathUtil.clamp(thickness, MIN_THICKNESS, MAX_THICKNESS);
			Arrays.fill(temperature, initialTemperature);
		}

		/** Slab of a body component, its thermal properties from its material. */
		static Slab forComponent(SymmetricComponent component, double initialTemperature) {
			Material material = ((ExternalComponent) component).getMaterial();
			double thickness = component.getThickness();
			if (material != null) {
				String name = material.getName().toLowerCase(Locale.ROOT);
				double rho = material.getDensity();
				if (name.contains("stainless") || name.contains("inconel") || name.contains("nickel")) {
					return new Slab(14.9, rho, 477, thickness, initialTemperature);
				}
				if (name.contains("steel") || name.contains("iron")) {
					return new Slab(60.5, rho, 434, thickness, initialTemperature);
				}
				if (name.contains("magnes")) {
					return new Slab(156, rho, 1024, thickness, initialTemperature);
				}
				if (name.contains("titan")) {
					return new Slab(21.9, rho, 522, thickness, initialTemperature);
				}
				if (name.contains("brass") || name.contains("copper") || name.contains("bronze")) {
					return new Slab(110, rho, 380, thickness, initialTemperature);
				}
				if (name.contains("alumin") || name.contains("dural") || MaterialGroup.METALS.equals(material.getGroup())) {
					return new Slab(ALUMINIUM_CONDUCTIVITY, rho, ALUMINIUM_SPECIFIC_HEAT, thickness, initialTemperature);
				}
			}
			return new Slab(LAMINATE_CONDUCTIVITY, LAMINATE_DENSITY, LAMINATE_SPECIFIC_HEAT, thickness,
					initialTemperature);
		}

		Slab copy() {
			Slab copy = new Slab(conductivity, density, specificHeat, thickness, 0);
			System.arraycopy(temperature, 0, copy.temperature, 0, NODES);
			return copy;
		}

		double getSurfaceTemperature() {
			return temperature[0];
		}

		/** Advance with convection h to the recovery temperature and radiation to the air. */
		void advance(double dt, double h, double recoveryTemperature, double airTemperature) {
			double tw = temperature[0];
			// Radiation linearised about the current surface temperature: eps sigma (Tw^4 - Te^4)
			// = hr (Tw - Te) with hr = eps sigma (Tw^2 + Te^2)(Tw + Te).
			double hr = EMISSIVITY * STEFAN_BOLTZMANN * (tw * tw + airTemperature * airTemperature)
					* (tw + airTemperature);
			conduct(dt, h + hr, h * recoveryTemperature + hr * airTemperature);
		}

		/** Advance with a fixed convection coefficient and no radiation (verification). */
		void advanceFixed(double dt, double h, double recoveryTemperature) {
			conduct(dt, h, h * recoveryTemperature);
		}

		/**
		 * One implicit-Euler step of the conduction through the slab with the surface flux
		 * q = flux - hTotal T_w (inner face insulated), solved by the Thomas algorithm.
		 */
		private void conduct(double dt, double hTotal, double flux) {
			if (!(dt > 0)) {
				return;
			}
			double dx = thickness / (NODES - 1);
			double g = conductivity / dx;
			// Heat capacity per area of a face node (half cell) and of an interior node, over dt
			double capacity = density * specificHeat * dx;
			double capFace = capacity * 0.5 / dt;
			double capInterior = capacity / dt;
			// Tridiagonal system: off-diagonals -g (none outside the slab), diagonal cap + g per
			// neighbour
			diag[0] = capFace + g;
			rhs[0] = capFace * temperature[0];
			for (int i = 1; i < NODES - 1; i++) {
				diag[i] = capInterior + g + g;
				rhs[i] = capInterior * temperature[i];
			}
			diag[NODES - 1] = capFace + g;
			rhs[NODES - 1] = capFace * temperature[NODES - 1];
			diag[0] += hTotal;
			rhs[0] += flux;
			for (int i = 1; i < NODES; i++) {
				double m = -g / diag[i - 1];
				diag[i] -= m * -g;
				rhs[i] -= m * rhs[i - 1];
			}
			temperature[NODES - 1] = rhs[NODES - 1] / diag[NODES - 1];
			for (int i = NODES - 2; i >= 0; i--) {
				temperature[i] = (rhs[i] - -g * temperature[i + 1]) / diag[i];
			}
		}
	}
}
