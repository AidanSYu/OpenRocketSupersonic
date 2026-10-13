package info.openrocket.core.aerodynamics;

import java.io.BufferedReader;
import java.io.File;
import java.io.IOException;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.file.RocketLoadException;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.Transition;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.rocketcomponent.position.AxialMethod;
import info.openrocket.core.util.CoordinateIF;

/**
 * Shared case definitions for {@link SubsonicUpstreamParityTest}.
 * <p>
 * This file is deliberately written against API that exists unchanged in upstream
 * OpenRocket ({@code unstable}), so the identical source can be dropped into an
 * upstream checkout to regenerate the golden fixture
 * {@code upstream-golden/subsonic_aero.csv} (see {@code upstream-golden/README.md}).
 */
final class SubsonicParityCases {

	static final String[] EXAMPLE_ROCKETS = {
			"A simple model rocket.ork",          // single stage, rounded fins, launch lug
			"Two stage high power rocket.ork",    // multistage, rail buttons, square fins
			"Three stage low power rocket.ork",   // three stages, freeform fins, lugs
			"Parallel booster staging.ork",       // parallel boosters, rail button
			"Pods--airframes and winglets.ork",   // pods, freeform winglets
			"Tube fin rocket.ork",                // tube fins
			"Base drag hack (short-wide).ork",    // transition / boattail
			"Simulation extensions.ork",          // airfoil fins
			"Clustered motors.ork",               // elliptical fins, two lugs
			"Chute release.ork",                  // rail button, rounded fins
	};

	static final String PROG_CONE_SQUARE = "prog:cone-cylinder-4-square-fins";
	static final String PROG_OGIVE_ROUNDED = "prog:ogive-3-rounded-fins-6mm";
	/** Flare (expanding transition), forward step and boattail: none of the examples exercise these. */
	static final String PROG_FLARE_STEP_BOATTAIL = "prog:flare-step-boattail";

	static final double[] MACHS = { 0.1, 0.3, 0.5, 0.7, 0.8 };
	static final double[] ALPHAS_DEG = { 0, 2, 8 };

	static final String[] QUANTITIES = { "CN", "CNa", "CPx", "Cm", "CD", "CDfriction", "CDpressure", "CDbase" };
	static final String HEADER = "rocket,mach,alpha_deg,comp_index,comp_type,comp_name,"
			+ String.join(",", QUANTITIES);

	/** Component index used for the whole-vehicle row (from getAerodynamicForces / getCP). */
	static final int TOTAL_INDEX = -1;

	private SubsonicParityCases() {
	}

	static List<String> allRocketNames() {
		List<String> names = new ArrayList<>(List.of(EXAMPLE_ROCKETS));
		names.add(PROG_CONE_SQUARE);
		names.add(PROG_OGIVE_ROUNDED);
		names.add(PROG_FLARE_STEP_BOATTAIL);
		return names;
	}

	static Rocket loadRocket(String name) throws RocketLoadException {
		if (PROG_CONE_SQUARE.equals(name)) {
			return makeRocket(Transition.Shape.CONICAL, 0.15, 0.025, 0.60,
					4, 0.08, 0.04, 0.04, 0.06, 0.003, FinSet.CrossSection.SQUARE);
		}
		if (PROG_OGIVE_ROUNDED.equals(name)) {
			return makeRocket(Transition.Shape.OGIVE, 0.20, 0.030, 0.70,
					3, 0.12, 0.06, 0.06, 0.08, 0.006, FinSet.CrossSection.ROUNDED);
		}
		if (PROG_FLARE_STEP_BOATTAIL.equals(name)) {
			return makeFlareStepBoattailRocket();
		}
		File f = examplesDir().resolve(name).toFile();
		return new GeneralRocketLoader(f).load().getRocket();
	}

	private static Path examplesDir() {
		for (String p : new String[] { "src/main/resources/datafiles/examples",
				"core/src/main/resources/datafiles/examples" }) {
			Path dir = Paths.get(p);
			if (Files.isDirectory(dir)) {
				return dir;
			}
		}
		throw new IllegalStateException("example .ork directory not found from " + Paths.get("").toAbsolutePath());
	}

	private static Rocket makeRocket(Transition.Shape noseShape, double noseLength, double radius,
			double bodyLength, int finCount, double root, double tip, double sweep, double span,
			double thickness, FinSet.CrossSection crossSection) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		NoseCone nose = new NoseCone(noseShape, noseLength, radius);
		stage.addChild(nose);
		BodyTube body = new BodyTube(bodyLength, radius, 0.001);
		stage.addChild(body);
		TrapezoidFinSet fins = new TrapezoidFinSet(finCount, root, tip, sweep, span);
		fins.setThickness(thickness);
		fins.setCrossSection(crossSection);
		body.addChild(fins);
		fins.setAxialMethod(AxialMethod.BOTTOM);
		fins.setAxialOffset(0);
		rocket.enableEvents();
		return rocket;
	}

	/**
	 * Ogive nose, 25 mm body, conical flare to 35 mm, a 40 mm tail section (an unfaired 5 mm forward
	 * step) carrying three square fins, then a conical boattail to 30 mm.
	 */
	private static Rocket makeFlareStepBoattailRocket() {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		stage.addChild(new NoseCone(Transition.Shape.OGIVE, 0.15, 0.025));
		stage.addChild(new BodyTube(0.30, 0.025, 0.001));
		stage.addChild(makeTransition(0.06, 0.025, 0.035));
		stage.addChild(new BodyTube(0.25, 0.035, 0.001));
		BodyTube tail = new BodyTube(0.15, 0.040, 0.001);
		stage.addChild(tail);
		TrapezoidFinSet fins = new TrapezoidFinSet(3, 0.10, 0.05, 0.05, 0.07);
		fins.setThickness(0.003);
		fins.setCrossSection(FinSet.CrossSection.SQUARE);
		tail.addChild(fins);
		fins.setAxialMethod(AxialMethod.BOTTOM);
		fins.setAxialOffset(0);
		stage.addChild(makeTransition(0.05, 0.040, 0.030));
		rocket.enableEvents();
		return rocket;
	}

	private static Transition makeTransition(double length, double foreRadius, double aftRadius) {
		Transition t = new Transition();
		t.setShapeType(Transition.Shape.CONICAL);
		t.setLength(length);
		t.setForeRadiusAutomatic(false);
		t.setAftRadiusAutomatic(false);
		t.setForeRadius(foreRadius);
		t.setAftRadius(aftRadius);
		return t;
	}

	/** Depth-first list of every component, the rocket itself first; the list index is the row key. */
	static List<RocketComponent> flatten(Rocket rocket) {
		List<RocketComponent> out = new ArrayList<>();
		addRecursive(rocket, out);
		return out;
	}

	private static void addRecursive(RocketComponent c, List<RocketComponent> out) {
		out.add(c);
		for (RocketComponent child : c.getChildren()) {
			addRecursive(child, out);
		}
	}

	/** One CSV row: identification plus the {@link #QUANTITIES} values in order. */
	static final class Row {
		final String rocket;
		final double mach;
		final double alphaDeg;
		final int compIndex;
		final String compType;
		final String compName;
		final double[] values;

		Row(String rocket, double mach, double alphaDeg, int compIndex, String compType, String compName,
				double[] values) {
			this.rocket = rocket;
			this.mach = mach;
			this.alphaDeg = alphaDeg;
			this.compIndex = compIndex;
			this.compType = compType;
			this.compName = compName;
			this.values = values;
		}

		String key() {
			return rocket + "|" + mach + "|" + alphaDeg + "|" + compIndex;
		}

		double get(String quantity) {
			for (int i = 0; i < QUANTITIES.length; i++) {
				if (QUANTITIES[i].equals(quantity)) {
					return values[i];
				}
			}
			throw new IllegalArgumentException(quantity);
		}

		String toCsv() {
			StringBuilder sb = new StringBuilder();
			sb.append(csvEscape(rocket)).append(',').append(mach).append(',').append(alphaDeg).append(',')
					.append(compIndex).append(',').append(compType).append(',').append(csvEscape(compName));
			for (double v : values) {
				sb.append(',').append(String.format(Locale.ROOT, "%.17g", v));
			}
			return sb.toString();
		}
	}

	/**
	 * Evaluate every (Mach, alpha) case for one rocket with a fresh {@link BarrowmanCalculator}, using
	 * default {@link FlightConditions} (ISA sea level, zero roll/pitch rate) exactly as the upstream
	 * {@code BarrowmanCalculatorTest} does.
	 */
	static List<Row> compute(String name, Rocket rocket) {
		List<Row> rows = new ArrayList<>();
		FlightConfiguration config = rocket.getSelectedConfiguration();
		List<RocketComponent> comps = flatten(rocket);
		for (double mach : MACHS) {
			for (double alphaDeg : ALPHAS_DEG) {
				BarrowmanCalculator calc = new BarrowmanCalculator();
				FlightConditions conditions = new FlightConditions(config);
				conditions.setMach(mach);
				conditions.setAOA(Math.toRadians(alphaDeg));
				WarningSet warnings = new WarningSet();

				CoordinateIF cp = calc.getCP(config, conditions, warnings);
				AerodynamicForces total = calc.getAerodynamicForces(config, conditions, warnings);
				rows.add(new Row(name, mach, alphaDeg, TOTAL_INDEX, "TOTAL", "TOTAL", new double[] {
						total.getCN(), cp.getWeight(), cp.getX(), total.getCm(),
						total.getCD(), total.getFrictionCD(), total.getPressureCD(), total.getBaseCD() }));

				Map<RocketComponent, AerodynamicForces> map = calc.getForceAnalysis(config, conditions, warnings);
				for (int i = 0; i < comps.size(); i++) {
					RocketComponent c = comps.get(i);
					AerodynamicForces f = map.get(c);
					if (f == null) {
						continue;
					}
					rows.add(new Row(name, mach, alphaDeg, i, c.getClass().getSimpleName(), c.getName(),
							new double[] { f.getCN(), f.getCP().getWeight(), f.getCP().getX(), f.getCm(),
									f.getCD(), f.getFrictionCD(), f.getPressureCD(), f.getBaseCD() }));
				}
			}
		}
		return rows;
	}

	static void writeCsv(List<Row> rows, Writer w) throws IOException {
		w.write(HEADER);
		w.write('\n');
		for (Row r : rows) {
			w.write(r.toCsv());
			w.write('\n');
		}
	}

	static List<Row> readCsv(BufferedReader reader) throws IOException {
		List<Row> rows = new ArrayList<>();
		String line = reader.readLine();
		if (!HEADER.equals(line)) {
			throw new IOException("unexpected header: " + line);
		}
		while ((line = reader.readLine()) != null) {
			if (line.isBlank()) {
				continue;
			}
			List<String> f = splitCsv(line);
			double[] values = new double[QUANTITIES.length];
			for (int i = 0; i < values.length; i++) {
				values[i] = Double.parseDouble(f.get(6 + i));
			}
			rows.add(new Row(f.get(0), Double.parseDouble(f.get(1)), Double.parseDouble(f.get(2)),
					Integer.parseInt(f.get(3)), f.get(4), f.get(5), values));
		}
		return rows;
	}

	static List<Row> readCsv(Path path) throws IOException {
		try (BufferedReader r = Files.newBufferedReader(path, StandardCharsets.UTF_8)) {
			return readCsv(r);
		}
	}

	private static String csvEscape(String s) {
		if (s.indexOf(',') < 0 && s.indexOf('"') < 0) {
			return s;
		}
		return '"' + s.replace("\"", "\"\"") + '"';
	}

	private static List<String> splitCsv(String line) {
		List<String> out = new ArrayList<>();
		StringBuilder cur = new StringBuilder();
		boolean quoted = false;
		for (int i = 0; i < line.length(); i++) {
			char ch = line.charAt(i);
			if (quoted) {
				if (ch == '"' && i + 1 < line.length() && line.charAt(i + 1) == '"') {
					cur.append('"');
					i++;
				} else if (ch == '"') {
					quoted = false;
				} else {
					cur.append(ch);
				}
			} else if (ch == '"') {
				quoted = true;
			} else if (ch == ',') {
				out.add(cur.toString());
				cur.setLength(0);
			} else {
				cur.append(ch);
			}
		}
		out.add(cur.toString());
		return out;
	}
}
