package info.openrocket.core.compare;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.SplittableRandom;

import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.EllipticalFinSet;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FreeformFinSet;
import info.openrocket.core.rocketcomponent.LaunchLug;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.ParallelStage;
import info.openrocket.core.rocketcomponent.PodSet;
import info.openrocket.core.rocketcomponent.RailButton;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.TubeFinSet;
import info.openrocket.core.rocketcomponent.position.AngleMethod;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.rocketcomponent.position.RadiusMethod;

/**
 * Port of OpenRocket Plus's campaign RandomRocketFactory for the comparison harness: compiles
 * against both programs and consumes random numbers exactly as the original, so a seed builds the
 * same rocket in both. Values only OpenRocket Plus has (the HEXAGONAL cross-section, the
 * leading-edge bevel) are drawn from OpenRocket Plus's list in both programs and applied through
 * {@link FuzzCompat}, which maps them to the nearest stock option and reports the substitution
 * ({@link Built#substitutions}).
 * <p>
 * Original description: deterministic generator of random but valid rockets for the aerodynamic
 * fuzz campaign.
 * <p>
 * {@code build(seed)} always returns the same geometry for the same seed (it uses a
 * {@link SplittableRandom} seeded with it and nothing else), so any finding is reproduced
 * from its seed alone. {@link Built#spec} is a human-readable description of the geometry.
 * <p>
 * Coverage: nose families (conical, ogive incl. secant/tangent, ellipsoid, power 0.1-1,
 * parabolic, Haack) at fineness 1-12, flat-faced (truncated) noses, 1-3 body tubes,
 * transitions (shoulders, flares, boattails), trapezoid / elliptical / freeform fins with every
 * cross-section (hexagonal with and without a leading-edge bevel), sweep 0-75 deg, 1-8 fins,
 * cant, tube fins, pods, parallel boosters, launch lugs, rail buttons and 1-3 axial stages.
 */
public final class FuzzRandomRocketFactory {

	public static final class Built {
		public final long seed;
		public final Rocket rocket;
		public final String spec;
		/** Feature tags (e.g. "fins:HEXAGONAL", "pods") for clustering findings. */
		public final List<String> features;
		public final double refRadius;
		public final double length;
		/** Substitutions made because the program lacks a drawn option (empty on OpenRocket Plus). */
		public final List<String> substitutions;

		Built(long seed, Rocket rocket, String spec, List<String> features, double refRadius, double length,
				List<String> substitutions) {
			this.seed = seed;
			this.rocket = rocket;
			this.spec = spec;
			this.features = features;
			this.refRadius = refRadius;
			this.length = length;
			this.substitutions = substitutions;
		}
	}

	private final SplittableRandom rnd;
	private final StringBuilder spec = new StringBuilder();
	private final List<String> features = new ArrayList<>();
	private final List<String> substitutions = new ArrayList<>();

	/** OpenRocket Plus's FinSet.CrossSection.values(), in declaration order. */
	static final String[] CROSS_SECTIONS = { "SQUARE", "ROUNDED", "AIRFOIL", "HEXAGONAL" };

	/** Transition.Shape.values() (the same six shapes, in the same order, in both programs). */
	static final String[] SHAPES = { "CONICAL", "OGIVE", "ELLIPSOID", "POWER", "PARABOLIC", "HAACK" };

	private void subst(String what) {
		if (what != null) {
			substitutions.add(what);
		}
	}

	private FuzzRandomRocketFactory(long seed) {
		this.rnd = new SplittableRandom(seed);
	}

	public static Built build(long seed) {
		FuzzRandomRocketFactory f = new FuzzRandomRocketFactory(seed);
		Rocket r = f.make();
		r.enableEvents();
		r.getSelectedConfiguration().setAllStages();
		double len = r.getSelectedConfiguration().getLengthAerodynamic();
		return new Built(seed, r, f.spec.toString(), f.features, f.refR, len, f.substitutions);
	}

	// ------------------------------------------------------------------ helpers

	private double u(double a, double b) {
		return a + (b - a) * rnd.nextDouble();
	}

	private double logU(double a, double b) {
		return Math.exp(u(Math.log(a), Math.log(b)));
	}

	private boolean p(double prob) {
		return rnd.nextDouble() < prob;
	}

	private int i(int a, int bInclusive) {
		return a + rnd.nextInt(bInclusive - a + 1);
	}

	private <T> T pick(T[] arr) {
		return arr[rnd.nextInt(arr.length)];
	}

	private void log(String fmt, Object... args) {
		spec.append(String.format(Locale.US, fmt, args)).append("; ");
	}

	private double refR;

	// ------------------------------------------------------------------ geometry

	private Rocket make() {
		Rocket rocket = new Rocket();
		refR = logU(0.005, 0.30);
		log("R=%.4f", refR);

		int stages = p(0.75) ? 1 : (p(0.7) ? 2 : 3);
		features.add("stages:" + stages);

		double r = refR;
		AxialStage sustainer = new AxialStage();
		rocket.addChild(sustainer);
		r = buildForebody(sustainer, r);
		r = buildBodyChain(sustainer, r, true, stages == 1);

		for (int s = 1; s < stages; s++) {
			AxialStage booster = new AxialStage();
			rocket.addChild(booster);
			log("stage%d", s);
			// Interstage: optional transition to a larger/smaller booster
			if (p(0.4)) {
				double rb = r * u(0.8, 1.6);
				addTransition(booster, r, rb, u(0.3, 2.0) * 2 * Math.max(r, rb), "interstage");
				r = rb;
			}
			r = buildBodyChain(booster, r, true, s == stages - 1);
		}
		return rocket;
	}

	private double buildForebody(AxialStage stage, double r) {
		double fineness = u(1.0, 12.0);
		double length = fineness * 2 * r;
		if (p(0.10)) {
			// Flat-faced / truncated nose: a transition with a finite fore radius.
			double rf = r * u(0.1, 0.8);
			Transition t = new Transition();
			t.setShapeType(pick(new Transition.Shape[] { Transition.Shape.CONICAL, Transition.Shape.OGIVE,
					Transition.Shape.ELLIPSOID }));
			t.setForeRadiusAutomatic(false);
			t.setAftRadiusAutomatic(false);
			t.setForeRadius(rf);
			t.setAftRadius(r);
			t.setLength(length * 0.6);
			stage.addChild(t);
			log("bluntNose(%s rf/r=%.2f L/D=%.2f)", t.getShapeType().name(), rf / r, length * 0.6 / (2 * r));
			features.add("nose:BLUNT_TRUNCATED");
			return r;
		}
		Transition.Shape shape = Transition.Shape.valueOf(pick(SHAPES));
		NoseCone nose = new NoseCone(shape, length, r);
		double param = 0;
		switch (shape) {
			case POWER:
				param = u(0.1, 1.0);
				break;
			case OGIVE:
				param = p(0.5) ? 1.0 : u(0.0, 1.0);
				break;
			case PARABOLIC:
				param = u(0.0, 1.0);
				break;
			case HAACK:
				param = u(0.0, 1.0 / 3.0);
				break;
			default:
				break;
		}
		if (shape.usesParameter()) {
			nose.setShapeParameter(param);
		}
		nose.setThickness(Math.min(0.002, r * 0.1));
		stage.addChild(nose);
		log("nose(%s p=%.3f L/D=%.2f)", shape.name(), param, fineness);
		features.add("nose:" + shape.name());
		return r;
	}

	/**
	 * Body tubes / transitions; the last tube gets the fin can; optionally a boattail.
	 */
	private double buildBodyChain(AxialStage stage, double r, boolean fins, boolean aftMost) {
		int tubes = i(1, 3);
		BodyTube last = null;
		for (int k = 0; k < tubes; k++) {
			if (k > 0 && p(0.3)) {
				double r2 = r * u(0.6, 1.5);
				addTransition(stage, r, r2, u(0.3, 3.0) * 2 * Math.max(r, r2), r2 > r ? "flare" : "shoulder");
				r = r2;
			}
			double ld = u(1.0, 15.0);
			BodyTube bt = new BodyTube(ld * 2 * r, r, Math.min(0.002, r * 0.08));
			bt.setOuterRadiusAutomatic(false);
			stage.addChild(bt);
			log("tube(L/D=%.2f r=%.4f)", ld, r);
			last = bt;
			if (p(0.2)) {
				addPods(bt, r);
			}
			if (p(0.1)) {
				addBoosters(bt, r);
			}
			if (p(0.35)) {
				addLugsOrButtons(bt, r);
			}
		}
		if (fins) {
			addFins(last, r);
		}
		if (aftMost && p(0.35)) {
			double ra = r * u(0.4, 0.95);
			addTransition(stage, r, ra, u(0.3, 2.0) * 2 * r, "boattail");
			r = ra;
		}
		return r;
	}

	private Transition addTransition(RocketComponent parent, double r1, double r2, double length, String kind) {
		Transition t = new Transition();
		Transition.Shape shape = pick(new Transition.Shape[] { Transition.Shape.CONICAL, Transition.Shape.OGIVE,
				Transition.Shape.ELLIPSOID, Transition.Shape.POWER, Transition.Shape.PARABOLIC,
				Transition.Shape.HAACK });
		t.setShapeType(shape);
		if (shape.usesParameter()) {
			t.setShapeParameter(shape == Transition.Shape.HAACK ? u(0, 1.0 / 3) : u(0.1, 1.0));
		}
		t.setForeRadiusAutomatic(false);
		t.setAftRadiusAutomatic(false);
		t.setForeRadius(r1);
		t.setAftRadius(r2);
		t.setLength(length);
		t.setThickness(Math.min(0.002, Math.min(r1, r2) * 0.1));
		parent.addChild(t);
		log("%s(%s %.4f->%.4f L=%.4f)", kind, shape.name(), r1, r2, length);
		features.add("transition:" + kind);
		return t;
	}

	private void addFins(BodyTube bt, double r) {
		double roll = rnd.nextDouble();
		if (roll < 0.05) {
			log("noFins");
			features.add("fins:NONE");
			return;
		}
		if (roll < 0.12) {
			addTubeFins(bt, r);
			return;
		}
		addFinSet(bt, r, "fins");
		if (p(0.08)) {
			addFinSet(bt, r, "fins2");
		}
		if (p(0.05)) {
			addTubeFins(bt, r);
		}
	}

	private void addFinSet(RocketComponent parent, double r, String label) {
		double root = u(0.5, 3.0) * 2 * r;
		double span = u(0.3, 2.0) * 2 * r;
		int count = i(1, 8);
		double kind = rnd.nextDouble();
		FinSet fins;
		String desc;
		if (kind < 0.6) {
			double taper = u(0, 1);
			double sweepDeg = u(0, 75);
			double sweep = span * Math.tan(Math.toRadians(sweepDeg));
			fins = new TrapezoidFinSet(count, root, root * taper, sweep, span);
			desc = String.format(Locale.US, "trap(n=%d cr=%.4f ct/cr=%.2f sweep=%.1fdeg span=%.4f)", count, root,
					taper, sweepDeg, span);
			features.add("finshape:TRAPEZOID");
		} else if (kind < 0.8) {
			EllipticalFinSet ef = new EllipticalFinSet();
			ef.setFinCount(count);
			ef.setLength(root);
			ef.setHeight(span);
			fins = ef;
			desc = String.format(Locale.US, "ellip(n=%d cr=%.4f span=%.4f)", count, root, span);
			features.add("finshape:ELLIPTICAL");
		} else {
			FreeformFinSet ff = new FreeformFinSet();
			ff.setFinCount(count);
			int npts = i(3, 7);
			ArrayList<double[]> pts = new ArrayList<>();
			pts.add(new double[] { 0, 0 });
			double[] xs = new double[npts - 2];
			for (int k = 0; k < xs.length; k++) {
				xs[k] = u(0.0, 1.6) * root;
			}
			java.util.Arrays.sort(xs);
			for (double x : xs) {
				pts.add(new double[] { x, u(0.2, 1.0) * span });
			}
			double end = Math.max(root, xs.length > 0 ? xs[xs.length - 1] + 0.05 * root : root);
			pts.add(new double[] { end, 0 });
			String ptsText = FuzzCompat.setFreeformPoints(ff, pts.toArray(new double[0][]));
			fins = ff;
			desc = String.format(Locale.US, "free(n=%d pts=%s)", count, ptsText.replace(",w=0.0", "")
					.replace(",0.0)", ")"));
			features.add("finshape:FREEFORM");
		}
		String cs = pick(CROSS_SECTIONS);
		subst(FuzzCompat.setCrossSection(fins, cs));
		double thick = u(0.01, 0.08) * root;
		fins.setThickness(thick);
		String bevel = "";
		if (cs.equals("HEXAGONAL") && p(0.5)) {
			double b = u(0.02, 0.3) * root;
			subst(FuzzCompat.setLeadingEdgeBevel(fins, b));
			bevel = String.format(Locale.US, " bevel=%.4f", b);
			features.add("fins:HEXAGONAL_BEVEL");
		}
		features.add("fins:" + cs);
		String cant = "";
		if (p(0.15)) {
			double c = u(-5, 5);
			fins.setCantAngle(Math.toRadians(c));
			cant = String.format(Locale.US, " cant=%.2fdeg", c);
			features.add("fins:CANT");
		}
		fins.setBaseRotation(Math.toRadians(u(0, 90)));
		parent.addChild(fins);
		fins.setAxialMethod(AxialMethod.BOTTOM);
		double offset = p(0.85) ? 0 : u(-0.5, 0.3) * root;
		fins.setAxialOffset(offset);
		log("%s %s %s t=%.4f%s%s off=%.4f", label, desc, cs, thick, bevel, cant, offset);
	}

	private void addTubeFins(BodyTube bt, double r) {
		TubeFinSet tf = new TubeFinSet();
		int n = i(3, 8);
		tf.setFinCount(n);
		double len = u(0.5, 3.0) * 2 * r;
		tf.setLength(len);
		boolean auto = p(0.6);
		if (auto) {
			tf.setOuterRadiusAutomatic(true);
		} else {
			tf.setOuterRadius(r * u(0.15, 0.6));
		}
		tf.setThickness(Math.min(0.0015, r * 0.05));
		bt.addChild(tf);
		tf.setAxialMethod(AxialMethod.BOTTOM);
		tf.setAxialOffset(0);
		log("tubeFins(n=%d L=%.4f auto=%b ro=%.4f)", n, len, auto, tf.getOuterRadius());
		features.add("fins:TUBE");
	}

	private void addPods(BodyTube bt, double r) {
		PodSet pods = new PodSet();
		int n = i(1, 4);
		pods.setInstanceCount(n);
		bt.addChild(pods);
		double pr = r * u(0.2, 0.6);
		pods.setRadiusMethod(RadiusMethod.RELATIVE);
		pods.setRadiusOffset(r + pr);
		pods.setAxialMethod(AxialMethod.BOTTOM);
		pods.setAxialOffset(-u(0, 0.5) * bt.getLength());
		NoseCone pn = new NoseCone(Transition.Shape.OGIVE, u(1, 4) * 2 * pr, pr);
		pods.addChild(pn);
		BodyTube pb = new BodyTube(u(2, 8) * 2 * pr, pr, Math.min(0.001, pr * 0.1));
		pb.setOuterRadiusAutomatic(false);
		pods.addChild(pb);
		if (p(0.5)) {
			addFinSet(pb, pr, "podFins");
		}
		log("pods(n=%d r=%.4f)", n, pr);
		features.add("pods");
	}

	private void addBoosters(BodyTube bt, double r) {
		ParallelStage ps = new ParallelStage();
		int n = i(2, 4);
		bt.addChild(ps);
		ps.setInstanceCount(n);
		ps.setAxialMethod(AxialMethod.BOTTOM);
		ps.setAxialOffset(0);
		ps.setRadius(RadiusMethod.SURFACE, 0.0);
		ps.setAngleMethod(AngleMethod.RELATIVE);
		double br = r * u(0.3, 0.8);
		NoseCone bn = new NoseCone(Transition.Shape.CONICAL, u(1, 4) * 2 * br, br);
		ps.addChild(bn);
		BodyTube bb = new BodyTube(Math.min(bt.getLength(), u(3, 10) * 2 * br), br, Math.min(0.001, br * 0.1));
		bb.setOuterRadiusAutomatic(false);
		ps.addChild(bb);
		addFinSet(bb, br, "boosterFins");
		log("boosters(n=%d r=%.4f)", n, br);
		features.add("boosters");
	}

	private void addLugsOrButtons(BodyTube bt, double r) {
		if (p(0.5)) {
			LaunchLug lug = new LaunchLug();
			lug.setOuterRadius(Math.max(0.002, r * u(0.05, 0.25)));
			lug.setThickness(lug.getOuterRadius() * 0.1);
			lug.setLength(r * u(0.5, 4));
			bt.addChild(lug);
			log("lug(ro=%.4f)", lug.getOuterRadius());
			features.add("lug");
		} else {
			RailButton rb = new RailButton(Math.max(0.004, r * u(0.05, 0.3)), Math.max(0.003, r * u(0.05, 0.2)));
			rb.setInstanceCount(i(1, 3));
			rb.setInstanceSeparation(bt.getLength() * 0.3);
			bt.addChild(rb);
			log("railButtons(n=%d od=%.4f)", rb.getInstanceCount(), rb.getOuterDiameter());
			features.add("railbutton");
		}
	}
}
