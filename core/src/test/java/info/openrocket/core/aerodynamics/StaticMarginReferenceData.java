package info.openrocket.core.aerodynamics;

import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.models.atmosphere.AtmosphericConditions;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.ExternalComponent;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;

/**
 * Wind-tunnel whole-vehicle normal-force slope and center of pressure used to validate the
 * supersonic static margin, with the model geometries and a helper that evaluates the
 * Barrowman calculator at one Mach number and angle of attack.
 */
final class StaticMarginReferenceData {

	private StaticMarginReferenceData() {
	}

	/**
	 * Arcas configuration 1 (L/d 18.20), fins on, zero cant, zero roll, NASA TN D-4014
	 * (Babb &amp; Fuller 1967): {Mach, CNa per degree, xCP in percent body length}. CNa is the
	 * secant slope between alpha = -4 and +4 deg read from figure 5(b) (CN against alpha, one
	 * grid unit per curve offset), xCP from figure 7.
	 * <p>
	 * These replace the 2026-05-02 digitization in
	 * paper/data/csv/arcas_wind_tunnel_combined_2026_05_02.csv, whose supersonic CNa
	 * (0.07-0.10 per deg) is about half the plotted slopes: at M 1.50 the fins-on curve rises
	 * from CN = -1.0 at -4 deg to +0.96 at +4 deg.
	 */
	static final double[][] ARCAS_SUPERSONIC = {
			{ 1.50, 0.243, 78.2 },
			{ 1.80, 0.216, 76.3 },
			{ 2.30, 0.184, 72.1 },
			{ 2.96, 0.165, 67.2 },
			{ 3.96, 0.145, 61.2 },
			{ 4.63, 0.140, 56.6 },
	};

	/**
	 * Arcas configuration 1 with the fins off, NASA TN D-4014 figure 5(a): {Mach, CN secant
	 * slope between -4 and +4 deg, per radian}.
	 */
	static final double[][] ARCAS_FINS_OFF = {
			{ 1.50, 2.35 },
			{ 1.80, 2.6 },
			{ 2.30, 3.5 },
			{ 2.96, 3.8 },
			{ 3.96, 4.1 },
			{ 4.63, 4.6 },
	};

	/**
	 * Army-Navy Basic Finner free-flight CNa per radian, DREV aeroballistic range, all eight
	 * multiple-fit reductions (Dupuis &amp; Hathaway, ADA636861, Table IX;
	 * paper/data/csv/ADA636861_basic_finner_cx0.csv): {Mach, CNa}.
	 */
	static final double[][] BASIC_FINNER_RANGE = {
			{ 1.077, 18.47 },
			{ 1.293, 18.27 },
			{ 1.832, 11.78 },
			{ 2.375, 10.52 },
			{ 2.718, 9.01 },
			{ 3.147, 8.69 },
			{ 3.734, 8.32 },
			{ 4.300, 7.74 },
	};

	/**
	 * Mean squared yaw (deg^2, column DBSQ) of each multiple-fit group of
	 * {@link #BASIC_FINNER_RANGE}, ADA636861 Table IX. The fits held the cubic normal-force term
	 * CNa3 at zero ("(*)" in the table), so each CNa is the effective linear coefficient of the
	 * yaw levels flown: about 1 deg rms up to M 3.15, 3.2 deg rms at M 3.73 and 4.30 (where the
	 * same fits determined a cubic pitching moment, Cma3 of -90).
	 */
	static final double[] BASIC_FINNER_RANGE_MEAN_SQUARED_YAW = { 0.9, 1.5, 0.7, 1.0, 1.9, 1.3, 10.1, 10.2 };

	/**
	 * Basic Finner single-shot CNa per radian in the transonic band, ADA636861 single-fit
	 * reductions (paper/data/csv/ADA636861_basic_finner_single_shots.csv): {Mach, CNa}.
	 */
	static final double[][] BASIC_FINNER_TRANSONIC_SHOTS = {
			{ 1.056, 18.73 },
			{ 1.058, 18.02 },
			{ 1.116, 18.50 },
			{ 1.254, 18.81 },
			{ 1.332, 16.29 },
			{ 1.377, 16.37 },
	};

	private static final double INCH = 0.0254;
	/** Arcas wind-tunnel model body length, TN D-4014 figure 1(a). */
	static final double ARCAS_LENGTH = 40.95 * INCH;
	/** Arcas wind-tunnel model body diameter. */
	static final double ARCAS_DIAMETER = 2.25 * INCH;

	/**
	 * Arcas configuration 1 wind-tunnel model, NASA TN D-4014 figure 1 (dimensions in
	 * inches): ogive nose reaching the 2.25 in body diameter at 9.375 in, cylinder to
	 * 39.14 in, boattail to the 1.47 in base at 40.95 in; four trapezoidal double-wedge fins,
	 * root chord 3.38, tip chord 2.165, span 2.103, 30 deg leading-edge sweep, unswept
	 * trailing edge, 0.150 thick at the root, root leading edge at 37.30.
	 */
	static Rocket makeArcasWindTunnelModel() {
		Rocket rocket = new Rocket();
		rocket.setName("Arcas TN D-4014 configuration 1");
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);

		double radius = ARCAS_DIAMETER / 2;
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 9.375 * INCH, radius);
		nose.setShapeParameter(1.0);
		nose.setFinish(ExternalComponent.Finish.SMOOTH);
		stage.addChild(nose);

		BodyTube body = new BodyTube((39.14 - 9.375) * INCH, radius, 0.001);
		body.setFinish(ExternalComponent.Finish.SMOOTH);
		stage.addChild(body);

		Transition boattail = new Transition();
		boattail.setShapeType(Transition.Shape.CONICAL);
		boattail.setLength(1.81 * INCH);
		boattail.setForeRadius(radius);
		boattail.setAftRadius(0.735 * INCH);
		boattail.setFinish(ExternalComponent.Finish.SMOOTH);
		stage.addChild(boattail);

		TrapezoidFinSet fins = new TrapezoidFinSet(4, 3.38 * INCH, 2.165 * INCH,
				2.103 * INCH * Math.tan(Math.toRadians(30)), 2.103 * INCH);
		fins.setCrossSection(FinSet.CrossSection.HEXAGONAL);
		fins.setThickness(0.150 * INCH);
		fins.setFinish(ExternalComponent.Finish.SMOOTH);
		fins.setAxialMethod(AxialMethod.TOP);
		fins.setAxialOffset((37.30 - 9.375) * INCH);
		body.addChild(fins);

		rocket.enableEvents();
		return rocket;
	}

	/**
	 * Whole-vehicle normal force at one Mach number and angle of attack.
	 *
	 * @return {CN / alpha (per radian), xCP (m from the nose)}
	 */
	static double[] evaluate(Rocket rocket, double mach, double alphaDeg) {
		FlightConfiguration config = rocket.getSelectedConfiguration();
		BarrowmanCalculator calc = new BarrowmanCalculator();
		FlightConditions conditions = new FlightConditions(config);
		conditions.setAtmosphericConditions(new AtmosphericConditions(288.15, 101325.0));
		conditions.setMach(mach);
		conditions.setAOA(Math.toRadians(alphaDeg));
		AerodynamicForces forces = calc.getAerodynamicForces(config, conditions, new WarningSet());
		double alpha = Math.toRadians(alphaDeg);
		double cnPerRad = alpha > 0 ? forces.getCN() / alpha : forces.getCP().getWeight();
		return new double[] { cnPerRad, forces.getCP().getX() };
	}
}
