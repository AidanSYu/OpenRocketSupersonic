package info.openrocket.core.file.rasaero;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import java.io.BufferedInputStream;
import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.document.OpenRocketDocumentFactory;
import info.openrocket.core.document.StorageOptions;
import info.openrocket.core.file.DatabaseMotorFinder;
import info.openrocket.core.file.DocumentLoadingContext;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.file.RocketLoadException;
import info.openrocket.core.file.openrocket.OpenRocketSaver;
import info.openrocket.core.file.rasaero.export.RASAeroSaver;
import info.openrocket.core.file.rasaero.importt.RASAeroLoader;
import info.openrocket.core.logging.ErrorSet;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FinSet;
import info.openrocket.core.rocketcomponent.NoseCone;
import info.openrocket.core.rocketcomponent.RailButton;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.rocketcomponent.TrapezoidFinSet;
import info.openrocket.core.util.BaseTestCase;

/**
 * CDX1 inputs that OpenRocket used to drop on import: the nose BluntRadius, the fin LERadius
 * and FX3, the fin sections other than Hexagonal/NACA/Rounded/Square, launch shoes and
 * protuberances. Each must arrive in the OpenRocket model, survive an .ork save/reload, and be
 * written back by the RASAero exporter so CDX1 -> ORK -> CDX1 preserves it.
 */
public class RASAeroCDX1FieldsRoundTripTest extends BaseTestCase {

	private static final double IN = 0.0254;
	/** The importer's inch conversion (39.37 /m) is not exactly 1/0.0254. */
	private static final double TOL = 1e-4 * IN;

	@TempDir
	Path tempDir;

	@BeforeEach
	public void clearMotorCache() {
		RASAeroMotorsLoader.clearAllMotors();
	}

	// ---------------------------------------------------------------- CDX1 fixture

	private static String fin(String section, double chord, double tip, double thickness, double leRadius,
			double fx1, double fx3) {
		return "      <Fin>\n"
				+ "        <Count>4</Count>\n"
				+ "        <Chord>" + chord + "</Chord>\n"
				+ "        <Span>3</Span>\n"
				+ "        <SweepDistance>2</SweepDistance>\n"
				+ "        <TipChord>" + tip + "</TipChord>\n"
				+ "        <Thickness>" + thickness + "</Thickness>\n"
				+ "        <LERadius>" + leRadius + "</LERadius>\n"
				+ "        <Location>" + chord + "</Location>\n"
				+ "        <AirfoilSection>" + section + "</AirfoilSection>\n"
				+ "        <FX1>" + fx1 + "</FX1>\n"
				+ "        <FX3>" + fx3 + "</FX3>\n"
				+ "      </Fin>\n";
	}

	private static String bodyTube(double length, String railGuide, double shoeArea, String fin,
			String protuberance) {
		return "    <BodyTube>\n"
				+ "      <PartType>BodyTube</PartType>\n"
				+ "      <Length>" + length + "</Length>\n"
				+ "      <Diameter>4</Diameter>\n"
				+ "      <LaunchLugDiameter>0</LaunchLugDiameter>\n"
				+ "      <LaunchLugLength>0</LaunchLugLength>\n"
				+ railGuide
				+ "      <LaunchShoeArea>" + shoeArea + "</LaunchShoeArea>\n"
				+ "      <Location>0</Location>\n"
				+ "      <Color>Black</Color>\n"
				+ "      <BoattailLength>0</BoattailLength>\n"
				+ "      <BoattailRearDiameter>0</BoattailRearDiameter>\n"
				+ "      <BoattailOffset>0</BoattailOffset>\n"
				+ "      <Overhang>0</Overhang>\n"
				+ fin
				+ protuberance
				+ "    </BodyTube>\n";
	}

	private static String railGuide(double d, double h) {
		return "      <RailGuideDiameter>" + d + "</RailGuideDiameter>\n"
				+ "      <RailGuideHeight>" + h + "</RailGuideHeight>\n";
	}

	private static final String NO_RAIL_GUIDE = railGuide(0, 0);

	private static final String PROTUBERANCE = "      <Protuberance>\n"
			+ "        <StreamlinedNoBaseDrag>0.5</StreamlinedNoBaseDrag>\n"
			+ "        <StreamlinedWithBaseDrag>0.25</StreamlinedWithBaseDrag>\n"
			+ "        <InclinedPlate1Angle>30</InclinedPlate1Angle>\n"
			+ "        <InclinedPlate1FrontalArea>0.36</InclinedPlate1FrontalArea>\n"
			+ "        <InclinedPlate2Angle>0</InclinedPlate2Angle>\n"
			+ "        <InclinedPlate2FrontalArea>0</InclinedPlate2FrontalArea>\n"
			+ "      </Protuberance>\n";

	/**
	 * One body tube per fin section (RASAero carries one fin set per tube). Tube 0 also has
	 * a launch shoe and protuberances, tube 1 a low-profile rail guide.
	 */
	static String fixture() {
		return "<RASAeroDocument>\n"
				+ "  <FileVersion>2</FileVersion>\n"
				+ "  <RocketDesign>\n"
				+ "    <NoseCone>\n"
				+ "      <PartType>NoseCone</PartType>\n"
				+ "      <Length>16</Length>\n"
				+ "      <Diameter>4</Diameter>\n"
				+ "      <Shape>Von Karman Ogive</Shape>\n"
				+ "      <BluntRadius>0.065</BluntRadius>\n"
				+ "      <Location>0</Location>\n"
				+ "      <Color>Black</Color>\n"
				+ "    </NoseCone>\n"
				// 0: Hexagonal, asymmetric bevels and an LE radius (Qu8k-like)
				+ bodyTube(20, NO_RAIL_GUIDE, 0.15, fin("Hexagonal", 10, 4, 0.25, 0.02, 0.75, 0.6), PROTUBERANCE)
				// 1: Double Wedge as in the TwoToTango files: FX3 = 0.25 is a hidden leftover
				+ bodyTube(20, railGuide(1.5, 0.7), 0, fin("Double Wedge", 4.69, 1.6, 0.1, 0.024, 0.8, 0.25), "")
				// 2: Hexagonal Blunt-Base: FX1 only
				+ bodyTube(20, NO_RAIL_GUIDE, 0, fin("Hexagonal Blunt-Base", 8, 4, 0.2, 0.01, 0.5, 0.3), "")
				// 3: Single Wedge: no FX inputs (the values are leftovers)
				+ bodyTube(20, NO_RAIL_GUIDE, 0, fin("Single Wedge", 8, 4, 0.2, 0, 0.5, 0.3), "")
				// 4: Biconvex with a stated (zero) LE radius
				+ bodyTube(20, NO_RAIL_GUIDE, 0, fin("Biconvex", 8, 4, 0.2, 0, 0, 0), "")
				// 5: NACA: LE radius and FX values are leftovers RASAero ignores
				+ bodyTube(20, NO_RAIL_GUIDE, 0, fin("Subsonic NACA", 8, 4, 0.2, 0.05, 1, 1), "")
				// 6: Rounded with a leftover FX1, as several corpus files have
				+ bodyTube(20, NO_RAIL_GUIDE, 0, fin("Rounded", 8, 4, 0.2, 0.03, 1.5, 0), "")
				+ "    <Surface>Smooth (Zero Roughness)</Surface>\n"
				+ "    <CP>0</CP>\n"
				+ "    <ModifiedBarrowman>False</ModifiedBarrowman>\n"
				+ "    <Turbulence>False</Turbulence>\n"
				+ "    <SustainerNozzle>0</SustainerNozzle>\n"
				+ "    <Booster1Nozzle>0</Booster1Nozzle>\n"
				+ "    <Booster2Nozzle>0</Booster2Nozzle>\n"
				+ "    <UseBooster1>False</UseBooster1>\n"
				+ "    <UseBooster2>False</UseBooster2>\n"
				+ "    <Comments />\n"
				+ "  </RocketDesign>\n"
				+ "</RASAeroDocument>\n";
	}

	// ---------------------------------------------------------------- helpers

	private static OpenRocketDocument importCDX1(String cdx1, WarningSet warningsOut) {
		RASAeroLoader loader = new RASAeroLoader();
		OpenRocketDocument doc = OpenRocketDocumentFactory.createEmptyRocket();
		DocumentLoadingContext context = new DocumentLoadingContext();
		context.setOpenRocketDocument(doc);
		context.setMotorFinder(new DatabaseMotorFinder());
		try {
			loader.loadFromStream(context,
					new BufferedInputStream(new ByteArrayInputStream(cdx1.getBytes(StandardCharsets.UTF_8))),
					"fixture");
		} catch (RocketLoadException | IOException e) {
			throw new RuntimeException(e);
		}
		if (warningsOut != null) {
			warningsOut.addAll(loader.getWarnings());
		}
		return doc;
	}

	private OpenRocketDocument saveAndReloadOrk(OpenRocketDocument doc) {
		File file = tempDir.resolve("roundtrip.ork").toFile();
		try (OutputStream out = new FileOutputStream(file)) {
			new OpenRocketSaver().save(out, doc, new StorageOptions(), new WarningSet(), new ErrorSet());
		} catch (IOException e) {
			fail("save failed: " + e.getMessage());
		}
		try {
			return new GeneralRocketLoader(file).load();
		} catch (RocketLoadException e) {
			fail("load failed: " + e.getMessage());
			return null;
		}
	}

	private static String orkXml(OpenRocketDocument doc) {
		ByteArrayOutputStream out = new ByteArrayOutputStream();
		StorageOptions options = new StorageOptions();
		try {
			new OpenRocketSaver().save(out, doc, options, new WarningSet(), new ErrorSet());
		} catch (IOException e) {
			fail("save failed: " + e.getMessage());
		}
		return out.toString(StandardCharsets.UTF_8);
	}

	private static String exportCDX1(OpenRocketDocument doc) {
		ErrorSet errors = new ErrorSet();
		String xml = new RASAeroSaver().marshalToRASAero(doc, new WarningSet(), errors);
		assertTrue(errors.isEmpty(), "export errors: " + errors);
		return xml;
	}

	private static List<BodyTube> tubes(Rocket rocket) {
		List<BodyTube> tubes = new ArrayList<>();
		for (RocketComponent c : rocket.getStage(0).getChildren()) {
			if (c instanceof BodyTube) {
				tubes.add((BodyTube) c);
			}
		}
		return tubes;
	}

	private static TrapezoidFinSet finOf(BodyTube tube) {
		for (RocketComponent c : tube.getChildren()) {
			if (c instanceof TrapezoidFinSet) {
				return (TrapezoidFinSet) c;
			}
		}
		fail("no fin set on " + tube.getName());
		return null;
	}

	private static RailButton buttonNamed(BodyTube tube, String name) {
		for (RocketComponent c : tube.getChildren()) {
			if (c instanceof RailButton && name.equals(c.getName())) {
				return (RailButton) c;
			}
		}
		return null;
	}

	private static NoseCone nose(Rocket rocket) {
		return (NoseCone) rocket.getStage(0).getChild(0);
	}

	private static void assertLength(double expectedInches, double actualMetres, String what) {
		assertEquals(expectedInches * IN, actualMetres, TOL, what);
	}

	/** Every field this test covers, in a form two rockets can be compared by. */
	private static String fingerprint(Rocket rocket) {
		StringBuilder sb = new StringBuilder();
		sb.append(String.format("nose blunt=%.5f%n", nose(rocket).getBluntTipRadius() / IN));
		for (BodyTube tube : tubes(rocket)) {
			TrapezoidFinSet f = finOf(tube);
			sb.append(String.format("%s x1=%.5f x3=%.5f tTE=%.5f rLE=%.5f%n", f.getCrossSection(),
					f.getLeadingEdgeBevelLength() / IN, f.getTrailingEdgeBevelLength() / IN,
					f.getTrailingEdgeThickness() / IN, f.getLeadingEdgeRadius() / IN));
			for (RocketComponent c : tube.getChildren()) {
				if (c instanceof RailButton b) {
					sb.append(String.format("  %s n=%d area=%.5f override=%b%n", b.getName(), b.getInstanceCount(),
							b.getTotalHeight() * b.getOuterDiameter() / (IN * IN), b.isCDOverridden()));
				}
			}
		}
		return sb.toString();
	}

	// ---------------------------------------------------------------- import

	@Test
	public void importMapsEveryField() {
		WarningSet warnings = new WarningSet();
		Rocket rocket = importCDX1(fixture(), warnings).getRocket();
		assertLength(0.065, nose(rocket).getBluntTipRadius(), "nose BluntRadius");

		List<BodyTube> tubes = tubes(rocket);
		assertEquals(7, tubes.size());

		// Hexagonal: both bevels as given, LE radius imported
		TrapezoidFinSet hex = finOf(tubes.get(0));
		assertEquals(FinSet.CrossSection.HEXAGONAL, hex.getCrossSection());
		assertLength(0.75, hex.getLeadingEdgeBevelLength(), "hexagonal FX1");
		assertLength(0.6, hex.getTrailingEdgeBevelLength(), "hexagonal FX3");
		assertLength(0.02, hex.getLeadingEdgeRadius(), "hexagonal LERadius");
		assertTrue(Double.isNaN(hex.getTrailingEdgeThickness()), "hexagonal trailing edge is sharp");

		// Double Wedge: hexagonal with no flat, x3 = half-span chord - FX1 (file FX3 ignored)
		TrapezoidFinSet dw = finOf(tubes.get(1));
		assertEquals(FinSet.CrossSection.HEXAGONAL, dw.getCrossSection());
		double cHalf = 0.5 * (4.69 + 1.6);
		assertLength(0.8, dw.getLeadingEdgeBevelLength(), "double wedge FX1");
		assertLength(cHalf - 0.8, dw.getTrailingEdgeBevelLength(), "double wedge trailing wedge");
		assertLength(0.024, dw.getLeadingEdgeRadius(), "double wedge LERadius");

		// Hexagonal Blunt-Base: FX1, no trailing wedge, blunt base of full thickness
		TrapezoidFinSet bb = finOf(tubes.get(2));
		assertEquals(FinSet.CrossSection.HEXAGONAL, bb.getCrossSection());
		assertLength(0.5, bb.getLeadingEdgeBevelLength(), "blunt-base FX1");
		assertEquals(0.0, bb.getTrailingEdgeBevelLength(), 0.0);
		assertEquals(bb.getThickness(), bb.getTrailingEdgeThickness(), 1e-12);

		// Single Wedge: the wedge spans the half-span chord, blunt base
		TrapezoidFinSet sw = finOf(tubes.get(3));
		assertEquals(FinSet.CrossSection.HEXAGONAL, sw.getCrossSection());
		assertLength(6, sw.getLeadingEdgeBevelLength(), "single wedge length = half-span chord");
		assertEquals(0.0, sw.getTrailingEdgeBevelLength(), 0.0);
		assertEquals(sw.getThickness(), sw.getTrailingEdgeThickness(), 1e-12);

		// Biconvex: AIRFOIL (K = 16/3) with a stated sharp LE
		TrapezoidFinSet bc = finOf(tubes.get(4));
		assertEquals(FinSet.CrossSection.AIRFOIL, bc.getCrossSection());
		assertEquals(0.0, bc.getLeadingEdgeRadius(), 0.0);
		assertTrue(Double.isNaN(bc.getLeadingEdgeBevelLength()));

		// NACA and Rounded: RASAero has no LE radius or FX inputs, so the leftovers are dropped
		for (int i : new int[] { 5, 6 }) {
			TrapezoidFinSet f = finOf(tubes.get(i));
			assertTrue(Double.isNaN(f.getLeadingEdgeRadius()), f.getCrossSection() + " LE radius");
			assertTrue(Double.isNaN(f.getLeadingEdgeBevelLength()), f.getCrossSection() + " FX1");
			assertTrue(Double.isNaN(f.getTrailingEdgeBevelLength()), f.getCrossSection() + " FX3");
		}
		assertEquals(FinSet.CrossSection.AIRFOIL, finOf(tubes.get(5)).getCrossSection());
		assertEquals(FinSet.CrossSection.ROUNDED, finOf(tubes.get(6)).getCrossSection());

		// No section falls back with an "Unknown fin cross section" warning any more
		assertFalse(warnings.toString().contains("Unknown fin cross section"), warnings.toString());

		// Launch shoe: two un-notched buttons whose frontal area is the RASAero input
		RailButton shoe = buttonNamed(tubes.get(0), RASAeroCommonConstants.LAUNCH_SHOE_COMPONENT_NAME);
		assertNotNull(shoe, "launch shoe imported");
		assertEquals(2, shoe.getInstanceCount());
		assertEquals(0.15 * IN * IN, shoe.getTotalHeight() * shoe.getOuterDiameter(), 1e-4 * IN * IN);
		assertEquals(shoe.getOuterDiameter(), shoe.getInnerDiameter(), 1e-12, "no notch");
		assertFalse(shoe.isCDOverridden());

		// Protuberances: one button per non-zero group, frontal area preserved
		RailButton noBase = buttonNamed(tubes.get(0), RASAeroCommonConstants.PROTUBERANCE_NO_BASE_COMPONENT_NAME);
		RailButton withBase = buttonNamed(tubes.get(0), RASAeroCommonConstants.PROTUBERANCE_WITH_BASE_COMPONENT_NAME);
		RailButton plate = buttonNamed(tubes.get(0),
				RASAeroCommonConstants.PROTUBERANCE_PLATE_COMPONENT_NAME_PREFIX + "30 deg");
		assertNotNull(noBase);
		assertNotNull(withBase);
		assertNotNull(plate);
		assertEquals(0.5 * IN * IN, noBase.getTotalHeight() * noBase.getOuterDiameter(), 1e-4 * IN * IN);
		assertEquals(0.25 * IN * IN, withBase.getTotalHeight() * withBase.getOuterDiameter(), 1e-4 * IN * IN);
		assertEquals(0.36 * IN * IN, plate.getTotalHeight() * plate.getOuterDiameter(), 1e-4 * IN * IN);
		assertEquals(1, plate.getInstanceCount());
		assertTrue(warnings.toString().contains("protuberances"), warnings.toString());

		// Low-profile rail guide (Proteus 6 size): ordinary drag model, no override
		RailButton guide = buttonNamed(tubes.get(1), "Rail Guide");
		assertNotNull(guide);
		assertFalse(guide.isCDOverridden());
	}

	// ---------------------------------------------------------------- .ork persistence

	@Test
	public void orkSaveAndReloadPreservesEveryField() {
		OpenRocketDocument imported = importCDX1(fixture(), null);
		String before = fingerprint(imported.getRocket());
		String after = fingerprint(saveAndReloadOrk(imported).getRocket());
		assertEquals(before, after);
	}

	@Test
	public void orkWritesNewElementsOnlyWhenStated() {
		String xml = orkXml(importCDX1(fixture(), null));
		assertTrue(xml.contains("<blunttipradius>"), "blunt tip radius saved");
		assertTrue(xml.contains("<trailingedgebevellength>"), "trailing-edge bevel saved");
		assertTrue(xml.contains("<leadingedgeradius>"), "leading-edge radius saved");

		// A rocket that never stated these writes none of the new elements.
		OpenRocketDocument plain = OpenRocketDocumentFactory.createNewRocket();
		BodyTube tube = new BodyTube();
		plain.getRocket().getStage(0).addChild(new NoseCone());
		plain.getRocket().getStage(0).addChild(tube);
		tube.addChild(new TrapezoidFinSet());
		String plainXml = orkXml(plain);
		assertFalse(plainXml.contains("blunttipradius"));
		assertFalse(plainXml.contains("trailingedgebevellength"));
		assertFalse(plainXml.contains("leadingedgeradius"));
	}

	// ---------------------------------------------------------------- export round trip

	@Test
	public void exportWritesTheFieldsBack() {
		String cdx1 = exportCDX1(saveAndReloadOrk(importCDX1(fixture(), null)));
		assertTrue(cdx1.contains("<BluntRadius>0.065"), cdx1);
		assertTrue(cdx1.contains("<AirfoilSection>Double Wedge</AirfoilSection>"), cdx1);
		assertTrue(cdx1.contains("<AirfoilSection>Hexagonal Blunt-Base</AirfoilSection>"), cdx1);
		assertTrue(cdx1.contains("<AirfoilSection>Single Wedge</AirfoilSection>"), cdx1);
		assertTrue(cdx1.contains("<AirfoilSection>Biconvex</AirfoilSection>"), cdx1);
		assertTrue(cdx1.contains("<AirfoilSection>Subsonic NACA</AirfoilSection>"), cdx1);
		assertTrue(cdx1.contains("<LERadius>0.02</LERadius>"), cdx1);
		assertTrue(cdx1.contains("<FX3>0.6</FX3>"), cdx1);
		assertTrue(cdx1.contains("<LaunchShoeArea>0.15"), cdx1);
		assertTrue(cdx1.contains("<Protuberance>"), cdx1);
		assertTrue(cdx1.contains("<InclinedPlate1Angle>30"), cdx1);
	}

	@Test
	public void cdx1ToOrkToCdx1PreservesEveryField() {
		OpenRocketDocument first = importCDX1(fixture(), null);
		String exported = exportCDX1(saveAndReloadOrk(first));
		OpenRocketDocument second = importCDX1(exported, null);
		assertEquals(fingerprint(first.getRocket()), fingerprint(second.getRocket()));
	}

	@Test
	public void plainOpenRocketFinsStillExportAsBefore() {
		// Fins that never came from RASAero keep the old section mapping and zero edge inputs.
		OpenRocketDocument doc = importCDX1(fixture(), null);
		for (BodyTube tube : tubes(doc.getRocket())) {
			TrapezoidFinSet f = finOf(tube);
			f.setLeadingEdgeBevelLength(Double.NaN);
			f.setTrailingEdgeBevelLength(Double.NaN);
			f.setTrailingEdgeThickness(Double.NaN);
			f.setLeadingEdgeRadius(Double.NaN);
		}
		nose(doc.getRocket()).setBluntTipRadius(Double.NaN);
		String cdx1 = exportCDX1(doc);
		assertFalse(cdx1.contains("Double Wedge") || cdx1.contains("Blunt-Base") || cdx1.contains("Single Wedge")
				|| cdx1.contains("Biconvex"), cdx1);
		assertTrue(cdx1.contains("<BluntRadius>0.0</BluntRadius>") || cdx1.contains("<BluntRadius>0</BluntRadius>"),
				cdx1);
	}
}
