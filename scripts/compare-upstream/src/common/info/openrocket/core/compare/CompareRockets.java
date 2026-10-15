package info.openrocket.core.compare;

import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.ExternalComponent;
import info.openrocket.core.rocketcomponent.FreeformFinSet;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;

/**
 * The geometries of OpenRocket Plus's aerodynamic reference benchmarks, built with API common to
 * both programs (same components, dimensions and call order as the OpenRocket Plus tests). Fin
 * sections go through {@link AeroCompat#applyFin}; {@code option} picks the stock section where
 * the stated one needs OpenRocket Plus features.
 * <p>
 * Each builder names the OpenRocket Plus method it reproduces.
 */
public final class CompareRockets {

	public static final double INCH = 0.0254;

	private CompareRockets() {
	}

	// ------------------------------------------------------------------
	// Basic Finner (SupersonicTestRockets.makeBasicFinner)
	// ------------------------------------------------------------------

	public static final double BF_D = 0.030;

	/** ADA636861 p. 3 / Fig. 2: single wedge, sharp LE (R 0.004 cal), 0.08-cal blunt TE. */
	public static FinSection basicFinnerSection() {
		double d = BF_D;
		double chord = 1.0 * d;
		double t = 0.08 * d;
		return new FinSection("HEXAGONAL", t, chord, 0, t, 0.004 * d);
	}

	public static Rocket basicFinner(String option) {
		Rocket rocket = new Rocket();
		rocket.setName("Basic Finner (ADA636861)");
		rocket.setPerfectFinish(true);
		AxialStage stage = new AxialStage();
		stage.setName("Sustainer");
		rocket.addChild(stage);
		double d = BF_D;
		NoseCone nose = new NoseCone(Transition.Shape.CONICAL, 2.84 * d, d / 2.0);
		nose.setName("10-deg Cone");
		nose.setThickness(0.001);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		BodyTube body = new BodyTube(7.16 * d, d / 2.0, 0.001);
		body.setName("Cylinder Afterbody");
		body.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(body);
		double finChord = 1.0 * d;
		double finSpan = 1.0 * d;
		TrapezoidFinSet fins = new TrapezoidFinSet(4, finChord, finChord, 0.0, finSpan);
		fins.setName("Rectangular Fins");
		AeroCompat.applyFin(fins, basicFinnerSection(), option);
		fins.setFinish(ExternalComponent.Finish.POLISHED);
		fins.setAxialMethod(AxialMethod.BOTTOM);
		body.addChild(fins);
		rocket.enableEvents();
		return rocket;
	}

	// ------------------------------------------------------------------
	// Air Force Modified Finner (SupersonicTestRockets.makeAirForceModifiedFinner)
	// ------------------------------------------------------------------

	public static FinSection affSection() {
		return FinSection.of("HEXAGONAL", 0.047 * BF_D);
	}

	public static Rocket airForceModifiedFinner(String option) {
		Rocket rocket = new Rocket();
		rocket.setName("Air Force Modified Finner (ARL-TR-6725)");
		rocket.setPerfectFinish(true);
		AxialStage stage = new AxialStage();
		stage.setName("Sustainer");
		rocket.addChild(stage);
		double d = BF_D;
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 2.5 * d, d / 2.0);
		nose.setShapeParameter(1.0);
		nose.setName("Tangent Ogive Nose");
		nose.setThickness(0.001);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		BodyTube body = new BodyTube(7.5 * d, d / 2.0, 0.001);
		body.setName("Cylinder Afterbody");
		body.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(body);
		TrapezoidFinSet fins = new TrapezoidFinSet(4, 1.33 * d, 0.66 * d, 0.67 * d, 0.50 * d);
		fins.setName("Clipped-Delta Fins");
		AeroCompat.applyFin(fins, affSection(), option);
		fins.setFinish(ExternalComponent.Finish.POLISHED);
		fins.setAxialMethod(AxialMethod.BOTTOM);
		body.addChild(fins);
		rocket.enableEvents();
		return rocket;
	}

	// ------------------------------------------------------------------
	// Arcas, NASA TN D-4014
	// ------------------------------------------------------------------

	public static final double ARCAS_LENGTH = 40.95 * INCH;
	public static final double ARCAS_DIAMETER = 2.25 * INCH;

	public static FinSection arcasStaticSection() {
		return FinSection.of("HEXAGONAL", 0.150 * INCH);
	}

	/** StaticMarginReferenceData.makeArcasWindTunnelModel. */
	public static Rocket arcasWindTunnelModel(String option) {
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
		AeroCompat.applyFin(fins, arcasStaticSection(), option);
		fins.setFinish(ExternalComponent.Finish.SMOOTH);
		fins.setAxialMethod(AxialMethod.TOP);
		fins.setAxialOffset((37.30 - 9.375) * INCH);
		body.addChild(fins);
		rocket.enableEvents();
		return rocket;
	}

	public static FinSection arcasAxialSection() {
		return new FinSection("HEXAGONAL", 0.123 * INCH, 1.487 * INCH, 1.286 * INCH, Double.NaN, Double.NaN);
	}

	/** ArcasTnD4014AxialForceTest.arcasModel (audited section, 0.73 secant ogive, 0.062 in tip radius). */
	public static Rocket arcasAxialModel(String option, StringBuilder notes) {
		Rocket rocket = new Rocket();
		rocket.setName("Arcas TN D-4014 configuration 1 (audited section)");
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		double radius = 2.25 * INCH / 2;
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 9.375 * INCH, radius);
		nose.setShapeParameter(0.73);
		notes.append(AeroCompat.bluntTip(nose, 0.062 * INCH));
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
		AeroCompat.applyFin(fins, arcasAxialSection(), option);
		fins.setFinish(ExternalComponent.Finish.SMOOTH);
		fins.setAxialMethod(AxialMethod.TOP);
		fins.setAxialOffset((37.30 - 9.375) * INCH);
		body.addChild(fins);
		rocket.enableEvents();
		return rocket;
	}

	// ------------------------------------------------------------------
	// NACA RM-10 (TN 3320 / Report 1160)
	// ------------------------------------------------------------------

	/** Sharp circular-arc fins: AIRFOIL with a zero leading-edge radius. */
	public static FinSection rm10Section(double scale) {
		return new FinSection("AIRFOIL", 0.907 * INCH * scale, Double.NaN, Double.NaN, Double.NaN, 0.0);
	}

	/** NacaRm10FinnedBodyDragBenchmarkTest.makeNacaRm10FullScale. */
	public static Rocket rm10FullScale(String option) {
		Rocket rocket = new Rocket();
		rocket.setName("NACA RM-10 (NACA TN 3320, full-scale)");
		rocket.setPerfectFinish(true);
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.PARABOLIC, 90 * INCH, 6.0 * INCH);
		nose.setShapeParameter(1.0);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		Transition aft = new Transition();
		aft.setShapeType(Transition.Shape.PARABOLIC);
		aft.setShapeParameter(1.0);
		aft.setForeRadiusAutomatic(false);
		aft.setForeRadius(6.0 * INCH);
		aft.setAftRadius(3.636 * INCH);
		aft.setLength(56.5 * INCH);
		aft.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(aft);
		double chord = 9.07 / Math.cos(Math.toRadians(60)) * INCH;
		double span = (17.94 - 4.873) * INCH;
		TrapezoidFinSet fins = new TrapezoidFinSet(4, chord, chord, span * Math.tan(Math.toRadians(60)), span);
		AeroCompat.applyFin(fins, rm10Section(1.0), option);
		fins.setFinish(ExternalComponent.Finish.POLISHED);
		FreeformFinSet onAfterbody = FreeformFinSet.convertFinSet(fins);
		onAfterbody.setAxialMethod(AxialMethod.TOP);
		onAfterbody.setAxialOffset((129 - 90) * INCH);
		aft.addChild(onAfterbody);
		rocket.enableEvents();
		return rocket;
	}

	/** NacaReport1160Rm10ComponentDragTest.rm10 (half scale). */
	public static Rocket rm10HalfScale(boolean withFins, String option) {
		double scale = 0.5;
		Rocket rocket = new Rocket();
		rocket.setPerfectFinish(true);
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.PARABOLIC, 90 * INCH * scale, 6.0 * INCH * scale);
		nose.setShapeParameter(1.0);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		Transition aft = new Transition();
		aft.setShapeType(Transition.Shape.PARABOLIC);
		aft.setShapeParameter(1.0);
		aft.setForeRadius(6.0 * INCH * scale);
		aft.setAftRadius(3.636 * INCH * scale);
		aft.setLength(56.5 * INCH * scale);
		aft.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(aft);
		if (withFins) {
			double chord = 9.07 / Math.cos(Math.toRadians(60)) * INCH * scale;
			double span = (17.94 - 4.873) * INCH * scale;
			TrapezoidFinSet fins = new TrapezoidFinSet(4, chord, chord, span * Math.tan(Math.toRadians(60)), span);
			AeroCompat.applyFin(fins, rm10Section(scale), option);
			fins.setFinish(ExternalComponent.Finish.POLISHED);
			FreeformFinSet onAfterbody = FreeformFinSet.convertFinSet(fins);
			onAfterbody.setAxialMethod(AxialMethod.TOP);
			onAfterbody.setAxialOffset((129 - 90) * INCH * scale);
			aft.addChild(onAfterbody);
		}
		rocket.enableEvents();
		return rocket;
	}

	// ------------------------------------------------------------------
	// Hypersonic cones (HypersonicConeDragBenchmarkTest.makeCone)
	// ------------------------------------------------------------------

	public static Rocket hypersonicCone(double halfAngleDeg) {
		double baseRadius = 0.025;
		double coneLength = baseRadius / Math.tan(Math.toRadians(halfAngleDeg));
		Rocket rocket = new Rocket();
		rocket.setName("Cone-" + halfAngleDeg + "deg");
		rocket.setPerfectFinish(true);
		AxialStage stage = new AxialStage();
		stage.setName("Sustainer");
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.CONICAL, coneLength, baseRadius);
		nose.setName("Cone");
		nose.setThickness(0.001);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		BodyTube body = new BodyTube(0.001, baseRadius, 0.001);
		body.setName("Base");
		body.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(body);
		rocket.enableEvents();
		return rocket;
	}

	// ------------------------------------------------------------------
	// NACA TN 3650 delta-wing vehicle (NacaTn3650TransonicFinDragTest.vehicle)
	// ------------------------------------------------------------------

	public static FinSection tn3650Section(double tc) {
		return FinSection.of("HEXAGONAL", tc * 2.0 / 3.0 * 18.61 * INCH);
	}

	public static Rocket tn3650Vehicle(double tc, boolean wings, String option) {
		Rocket rocket = new Rocket();
		rocket.setPerfectFinish(true);
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 17.5 * INCH, 2.5 * INCH);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		BodyTube body = new BodyTube((55.063 - 17.5) * INCH, 2.5 * INCH, 0.002);
		body.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(body);
		if (wings) {
			double root = 18.61 * INCH;
			double span = 10.745 * INCH;
			TrapezoidFinSet w = new TrapezoidFinSet(2, root, 0.0, root, span);
			AeroCompat.applyFin(w, tn3650Section(tc), option);
			w.setFinish(ExternalComponent.Finish.POLISHED);
			w.setAxialMethod(AxialMethod.TOP);
			w.setAxialOffset((41.48 - 18.61 - 17.5) * INCH);
			body.addChild(w);
		}
		rocket.enableEvents();
		return rocket;
	}

	// ------------------------------------------------------------------
	// AGARD-B (SupersonicTestRockets.makeAgardB)
	// ------------------------------------------------------------------

	public static Rocket agardB() {
		Rocket rocket = new Rocket();
		rocket.setName("AGARD-B");
		rocket.setPerfectFinish(true);
		AxialStage stage = new AxialStage();
		stage.setName("Sustainer");
		rocket.addChild(stage);
		double d = 0.05;
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 3.0 * d, d / 2.0);
		nose.setShapeParameter(1.0);
		nose.setName("Ogive Nose");
		nose.setThickness(0.002);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		BodyTube body = new BodyTube(5.5 * d, d / 2.0, 0.001);
		body.setName("Body Tube");
		body.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(body);
		double rootChord = 2.598 * d;
		double span = 1.5 * d;
		double tipChord = 0.001 * d;
		double sweepLength = rootChord - tipChord;
		TrapezoidFinSet fins = new TrapezoidFinSet(2, rootChord, tipChord, sweepLength, span);
		AeroCompat.applyFin(fins, FinSection.of("AIRFOIL", 0.002), "native");
		fins.setFinish(ExternalComponent.Finish.POLISHED);
		fins.setAxialMethod(AxialMethod.TOP);
		fins.setAxialOffset(0.507 * d);
		fins.setName("Delta Wing");
		body.addChild(fins);
		rocket.enableEvents();
		return rocket;
	}

	// ------------------------------------------------------------------
	// NACA RM A52H28 noses (SupersonicTestRockets.buildNacaModel)
	// ------------------------------------------------------------------

	public static final String[] A52_SHAPES = { "LD-Haack", "LV-Ogive", "Cone", "Paraboloid", "Power-Quarter" };

	public static Rocket nacaA52Nose(int shapeId) {
		switch (shapeId) {
			case 0:
				return nacaModel("LD-Haack", Transition.Shape.HAACK, 3.0, 0.0);
			case 1:
				return nacaModel("LV-Ogive", Transition.Shape.OGIVE, 2.93, 1.0);
			case 2:
				return nacaModel("Cone", Transition.Shape.POWER, 3.0, 1.0);
			case 3:
				return nacaModel("Paraboloid", Transition.Shape.POWER, 3.0, 0.5);
			default:
				return nacaModel("Power-Quarter", Transition.Shape.POWER, 3.0, 0.25);
		}
	}

	private static Rocket nacaModel(String shapeName, Transition.Shape shapeType, double lOverD, double shapeParameter) {
		Rocket rocket = new Rocket();
		rocket.setName("NACA A52H28 " + shapeName);
		rocket.setPerfectFinish(true);
		AxialStage stage = new AxialStage();
		stage.setName("Sustainer");
		rocket.addChild(stage);
		double d = 0.04445;
		NoseCone nose = new NoseCone(shapeType, lOverD * d, d / 2.0);
		if (!Double.isNaN(shapeParameter)) {
			nose.setShapeParameter(shapeParameter);
		}
		nose.setName(shapeName);
		nose.setThickness(0.002);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		rocket.enableEvents();
		return rocket;
	}

	// ------------------------------------------------------------------
	// NACA TN 3393 ogive-cylinder (SupersonicTestRockets.makeNacaTn3393OgiveCylinder)
	// ------------------------------------------------------------------

	public static Rocket tn3393OgiveCylinder(boolean perfectFinish) {
		Rocket rocket = new Rocket();
		rocket.setName("NACA TN 3393 Ogive-Cylinder l/d=5");
		rocket.setPerfectFinish(perfectFinish);
		AxialStage stage = new AxialStage();
		stage.setName("Sustainer");
		rocket.addChild(stage);
		double d = 0.05;
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 3.12 * d, d / 2.0);
		nose.setShapeParameter(1.0);
		nose.setName("Ogive Nose");
		nose.setThickness(0.001);
		nose.setFinish(perfectFinish ? ExternalComponent.Finish.POLISHED : ExternalComponent.Finish.NORMAL);
		stage.addChild(nose);
		BodyTube body = new BodyTube((5.0 - 3.12) * d, d / 2.0, 0.001);
		body.setName("Cylinder Afterbody");
		body.setFinish(perfectFinish ? ExternalComponent.Finish.POLISHED : ExternalComponent.Finish.NORMAL);
		stage.addChild(body);
		rocket.enableEvents();
		return rocket;
	}

	// ------------------------------------------------------------------
	// Hart RM L52E06 (BaseDragForebodyViscousTest.hartBody)
	// ------------------------------------------------------------------

	public static final double HART_DIAMETER = 5.0 * INCH;
	public static final double HART_LENGTH = 55.0 * INCH;

	public static Rocket hartBody(boolean fins) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.OGIVE, 3.5 * HART_DIAMETER, HART_DIAMETER / 2);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		BodyTube tube = new BodyTube(HART_LENGTH - 3.5 * HART_DIAMETER, HART_DIAMETER / 2, 0.002);
		tube.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(tube);
		if (fins) {
			double span = 6.98 * INCH;
			TrapezoidFinSet f = new TrapezoidFinSet(4, 8.38 * INCH, 1.38 * INCH, span, span);
			AeroCompat.applyFin(f, FinSection.of("SQUARE", 0.091 * INCH), "native");
			f.setFinish(ExternalComponent.Finish.POLISHED);
			f.setAxialMethod(AxialMethod.BOTTOM);
			f.setAxialOffset(0);
			tube.addChild(f);
		}
		rocket.enableEvents();
		return rocket;
	}

	// ------------------------------------------------------------------
	// NASA TM X-653 (SupersonicTestRockets.makeNasaTmX653SharpConeCylinderBluntFins)
	// ------------------------------------------------------------------

	public static Rocket tmX653(boolean withFins) {
		Rocket rocket = new Rocket();
		rocket.setName("NASA TM X-653 NSCFB");
		rocket.setPerfectFinish(true);
		AxialStage stage = new AxialStage();
		stage.setName("Sustainer");
		rocket.addChild(stage);
		double d = 0.03175;
		NoseCone nose = new NoseCone(Transition.Shape.CONICAL, 2.0 * d, d / 2.0);
		nose.setName("Sharp Cone");
		nose.setThickness(0.001);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		BodyTube body = new BodyTube(3.37 * d, d / 2.0, 0.001);
		body.setName("Cylinder Body");
		body.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(body);
		TrapezoidFinSet fins = new TrapezoidFinSet(4, 1.37 * d, 0.0, 1.37 * d, 0.5 * d);
		fins.setName("Blunt Fins");
		AeroCompat.applyFin(fins, FinSection.of("ROUNDED", 0.05 * d), "native");
		fins.setFinish(ExternalComponent.Finish.POLISHED);
		fins.setAxialMethod(AxialMethod.TOP);
		fins.setAxialOffset(body.getLength() - 1.37 * d);
		body.addChild(fins);
		rocket.enableEvents();
		if (!withFins) {
			// NasaTmX653K1FloorTest.computeFinIncrement: fins removed, 2 d cylinder of N_B C
			BodyTube tube = (BodyTube) rocket.getChild(0).getChild(1);
			tube.removeChild(0);
			tube.setLength(2.0 * (2 * tube.getOuterRadius()));
		}
		return rocket;
	}

	// ------------------------------------------------------------------
	// Finless cone-cylinders (SupersonicBodyLiftValidationTest.coneCylinder)
	// ------------------------------------------------------------------

	public static Rocket coneCylinder(double noseFineness, double afterbodyFineness) {
		double d = 0.0762;
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.CONICAL, noseFineness * d, d / 2);
		nose.setFinish(ExternalComponent.Finish.POLISHED);
		stage.addChild(nose);
		if (afterbodyFineness > 0) {
			BodyTube body = new BodyTube(afterbodyFineness * d, d / 2, 0.001);
			body.setFinish(ExternalComponent.Finish.POLISHED);
			stage.addChild(body);
		}
		rocket.enableEvents();
		return rocket;
	}

	// ------------------------------------------------------------------
	// Ackeret fin rocket (AckeretFinWaveDragBenchmarkTest.makeControlledFinRocket)
	// ------------------------------------------------------------------

	public static Object[] ackeretFinRocket(double thickness, double rootChord, double tipChord, double sweep,
			double finHeight, int finCount, FinSection section, String option) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		stage.setName("Stage");
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(Transition.Shape.CONICAL, 0.15, 0.025);
		nose.setName("Nose");
		nose.setThickness(0.002);
		stage.addChild(nose);
		BodyTube body = new BodyTube(0.60, 0.025, 0.001);
		body.setName("Body");
		stage.addChild(body);
		TrapezoidFinSet fins = new TrapezoidFinSet(finCount, rootChord, tipChord, sweep, finHeight);
		AeroCompat.applyFin(fins, section, option);
		fins.setAxialMethod(AxialMethod.BOTTOM);
		fins.setName("Test Fins");
		body.addChild(fins);
		rocket.enableEvents();
		return new Object[] { rocket, fins };
	}
}
