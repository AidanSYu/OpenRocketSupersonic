package info.openrocket.core.compare;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import javax.xml.XMLConstants;
import javax.xml.parsers.DocumentBuilderFactory;

import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.Node;
import org.w3c.dom.NodeList;

/**
 * ALX1 (original RASAero) to CDX1 (RASAero II) transcription, copied verbatim from OpenRocket
 * Plus's RASAeroPublishedComparisonTest so both programs import byte-identical CDX1 text.
 */
final class Alx1Transcriber {

	private Alx1Transcriber() {
	}

	static boolean isAlx1(File f) {
		return f.getName().toLowerCase(Locale.ROOT).endsWith(".alx1");
	}

	static String alx1ToCdx1(File alx1) throws Exception {
		return alx1ToCdx1(alx1, 0);
	}

	/** As {@link #alx1ToCdx1(File)} with an assumed launch-lug length (inches; diagnostics only). */
	static String alx1ToCdx1(File alx1, double lugLengthIn) throws Exception {
		DocumentBuilderFactory dbf = DocumentBuilderFactory.newInstance();
		dbf.setNamespaceAware(true);
		dbf.setFeature("http://apache.org/xml/features/disallow-doctype-decl", true);
		dbf.setFeature(XMLConstants.FEATURE_SECURE_PROCESSING, true);
		dbf.setExpandEntityReferences(false);
		Document d = dbf.newDocumentBuilder().parse(alx1);

		Element rocket = classElement(d, "RocketClass");
		Element fin = classElement(d, "FinClass");
		Element finCan = classElement(d, "FinCanClass");
		Element boatTail = classElement(d, "BoatTailClass");
		Element site = classElement(d, "LaunchSiteClass");
		Element rec = classElement(d, "RecoveryClass");

		double nc = num(rocket, "NC_length");
		double bt = num(rocket, "BodyTubeLength");
		double dia = num(rocket, "MaxDiameter");
		double btEnd = nc + bt;
		boolean hasFinCan = finCan != null && num(finCan, "Length") > 0;
		double finLocation = btEnd - num(fin, "OffsetfromNose");
		double btLen = boatTail == null ? 0 : num(boatTail, "Length");
		double nozzle = num(rocket, "NozzleDiameter");
		double cg = num(rocket, "CGLoc");

		String shape = text(rocket, "NC_type");
		if ("Ogive".equals(shape)) {
			shape = "Tangent Ogive";
		} else if ("Conic".equals(shape)) {
			shape = "Conical";
		}

		String attach = "<LaunchLugDiameter>" + fmt(num(rocket, "LaunchLugdiameter")) + "</LaunchLugDiameter>"
				+ "<LaunchLugLength>" + fmt(lugLengthIn) + "</LaunchLugLength>"
				+ "<RailGuideDiameter>" + fmt(num(rocket, "RailGuideDiameter")) + "</RailGuideDiameter>"
				+ "<RailGuideHeight>" + fmt(num(rocket, "RailGuideHeight")) + "</RailGuideHeight>"
				+ "<LaunchShoeArea>" + fmt(num(rocket, "LaunchShoeArea")) + "</LaunchShoeArea>";
		String noAttach = "<LaunchLugDiameter>0</LaunchLugDiameter><LaunchLugLength>0</LaunchLugLength>"
				+ "<RailGuideDiameter>0</RailGuideDiameter><RailGuideHeight>0</RailGuideHeight>"
				+ "<LaunchShoeArea>0</LaunchShoeArea>";
		String finXml = "<Fin><Count>" + (int) Math.round(num(fin, "Count")) + "</Count><Chord>" + fmt(num(fin, "RootChord"))
				+ "</Chord><Span>" + fmt(num(fin, "Span")) + "</Span><SweepDistance>" + fmt(num(fin, "SweepDistance"))
				+ "</SweepDistance><TipChord>" + fmt(num(fin, "TipChord")) + "</TipChord><Thickness>"
				+ fmt(num(fin, "Thickness")) + "</Thickness><LERadius>" + fmt(num(fin, "LERadius"))
				+ "</LERadius><Location>" + fmt(finLocation) + "</Location><AirfoilSection>"
				+ esc(text(fin, "Airfoiltype")) + "</AirfoilSection><FX1>" + fmt(num(fin, "FX1")) + "</FX1><FX3>"
				+ fmt(num(fin, "FX3")) + "</FX3></Fin>";

		StringBuilder x = new StringBuilder();
		x.append("<RASAeroDocument>\n<FileVersion>2</FileVersion>\n<RocketDesign>\n");
		x.append("<NoseCone><PartType>NoseCone</PartType><Length>").append(fmt(nc)).append("</Length><Diameter>")
				.append(fmt(dia)).append("</Diameter><Shape>").append(esc(shape)).append("</Shape><BluntRadius>")
				.append(fmt(num(rocket, "NC_BluntRadius"))).append("</BluntRadius><Location>0</Location></NoseCone>\n");
		x.append("<BodyTube><PartType>BodyTube</PartType><Length>").append(fmt(bt)).append("</Length><Diameter>")
				.append(fmt(dia)).append("</Diameter>").append(hasFinCan ? noAttach : attach).append("<Location>")
				.append(fmt(nc)).append("</Location><BoattailLength>").append(fmt(btLen))
				.append("</BoattailLength><BoattailRearDiameter>")
				.append(fmt(btLen > 0 ? num(boatTail, "Diameter") : 0))
				.append("</BoattailRearDiameter><BoattailOffset>0</BoattailOffset><Overhang>0</Overhang>")
				.append(hasFinCan ? "" : finXml).append("</BodyTube>\n");
		if (hasFinCan) {
			double fcLen = num(finCan, "Length");
			x.append("<FinCan><PartType>FinCan</PartType><Length>").append(fmt(fcLen)).append("</Length><Diameter>")
					.append(fmt(num(finCan, "OuterDiameter"))).append("</Diameter><InsideDiameter>").append(fmt(dia))
					.append("</InsideDiameter>").append(attach).append("<Location>").append(fmt(btEnd))
					.append("</Location><ShoulderLength>").append(fmt(num(finCan, "ShoulderLength")))
					.append("</ShoulderLength><Offset>").append(fmt(-fcLen)).append("</Offset>").append(finXml)
					.append("</FinCan>\n");
		}
		if (btLen > 0) {
			x.append("<BoatTail><PartType>BoatTail</PartType><Length>").append(fmt(btLen)).append("</Length><Diameter>")
					.append(fmt(dia)).append("</Diameter><RearDiameter>").append(fmt(num(boatTail, "Diameter")))
					.append("</RearDiameter><Location>").append(fmt(btEnd)).append("</Location></BoatTail>\n");
		}
		x.append("<Surface>").append(esc(text(rocket, "SurfaceFinish"))).append("</Surface><CP>0</CP>");
		x.append("<ModifiedBarrowman>").append(bool(text(rocket, "barrowman"))).append("</ModifiedBarrowman>");
		x.append("<Turbulence>").append(bool(text(rocket, "turbulence"))).append("</Turbulence>");
		x.append("<SustainerNozzle>").append(fmt(nozzle)).append("</SustainerNozzle><Booster1Nozzle>0</Booster1Nozzle>")
				.append("<Booster2Nozzle>0</Booster2Nozzle><UseBooster1>False</UseBooster1><UseBooster2>False</UseBooster2>");
		x.append("<Comments>Transcribed by ORP from ").append(esc(alx1.getName())).append("</Comments>\n</RocketDesign>\n");

		x.append("<LaunchSite><Altitude>").append(fmt(num(site, "Altitude"))).append("</Altitude><Pressure>")
				.append(fmt(num(site, "Pressure"))).append("</Pressure><RodAngle>").append(fmt(num(site, "RodAngle")))
				.append("</RodAngle><RodLength>").append(fmt(num(site, "RodLength"))).append("</RodLength><Temperature>")
				.append(fmt(num(site, "Temperature"))).append("</Temperature><WindSpeed>")
				.append(fmt(num(site, "WindSpeed"))).append("</WindSpeed></LaunchSite>\n");

		List<String> events = array(d, rec, "Events");
		List<String> types = array(d, rec, "EventTypes");
		List<String> devices = array(d, rec, "DeviceType");
		List<String> sizes = array(d, rec, "Size");
		List<String> alts = array(d, rec, "Altitude");
		x.append("<Recovery>");
		for (int i = 0; i < 2; i++) {
			int n = i + 1;
			x.append("<Altitude").append(n).append('>').append(get(alts, i, "1000")).append("</Altitude").append(n).append('>');
			x.append("<DeviceType").append(n).append('>').append(esc(get(devices, i, "None"))).append("</DeviceType").append(n).append('>');
			x.append("<Event").append(n).append('>').append(bool(get(events, i, "False"))).append("</Event").append(n).append('>');
			x.append("<Size").append(n).append('>').append(get(sizes, i, "1")).append("</Size").append(n).append('>');
			x.append("<EventType").append(n).append('>').append(esc(get(types, i, "None"))).append("</EventType").append(n).append('>');
			x.append("<CD").append(n).append(">1.33</CD").append(n).append('>');
		}
		x.append("</Recovery>\n<MachAlt />\n");

		x.append("<SimulationList><Simulation><SustainerEngine>").append(esc(text(rocket, "EngineName")))
				.append("</SustainerEngine><SustainerLaunchWt>").append(fmt(num(rocket, "TotalWeight")))
				.append("</SustainerLaunchWt><SustainerNozzleDiameter>").append(fmt(nozzle))
				.append("</SustainerNozzleDiameter>");
		if (cg > 0) {
			x.append("<SustainerCG>").append(fmt(cg)).append("</SustainerCG>");
		}
		x.append("<SustainerIgnitionDelay>0</SustainerIgnitionDelay><Booster1LaunchWt>0</Booster1LaunchWt>"
				+ "<Booster1SeparationDelay>0</Booster1SeparationDelay><Booster1IgnitionDelay>0</Booster1IgnitionDelay>"
				+ "<Booster1CG>0</Booster1CG><Booster1NozzleDiameter>0</Booster1NozzleDiameter>"
				+ "<IncludeBooster1>False</IncludeBooster1><Booster2LaunchWt>0</Booster2LaunchWt>"
				+ "<Booster2Delay>0</Booster2Delay><Booster2CG>0</Booster2CG><Booster2NozzleDiameter>0</Booster2NozzleDiameter>"
				+ "<IncludeBooster2>False</IncludeBooster2></Simulation></SimulationList>\n</RASAeroDocument>\n");
		return x.toString();
	}

	private static Element classElement(Document d, String localName) {
		NodeList nl = d.getElementsByTagNameNS("*", localName);
		return nl.getLength() == 0 ? null : (Element) nl.item(0);
	}

	private static Element child(Element parent, String name) {
		if (parent == null) {
			return null;
		}
		for (Node n = parent.getFirstChild(); n != null; n = n.getNextSibling()) {
			if (n instanceof Element e && name.equals(e.getLocalName() != null ? e.getLocalName() : e.getNodeName())) {
				return e;
			}
		}
		return null;
	}

	private static String text(Element parent, String name) {
		Element e = child(parent, name);
		return e == null ? "" : e.getTextContent().trim();
	}

	private static double num(Element parent, String name) {
		String t = text(parent, name);
		return t.isEmpty() ? 0 : Double.parseDouble(t);
	}

	/** Items of the SOAP array referenced by {@code href} from {@code parent}'s child {@code name}. */
	private static List<String> array(Document d, Element parent, String name) {
		List<String> out = new ArrayList<>();
		Element ref = child(parent, name);
		if (ref == null) {
			return out;
		}
		String id = ref.getAttribute("href").replace("#", "");
		NodeList arrays = d.getElementsByTagNameNS("*", "Array");
		for (int i = 0; i < arrays.getLength(); i++) {
			Element a = (Element) arrays.item(i);
			if (id.equals(a.getAttribute("id"))) {
				for (Node n = a.getFirstChild(); n != null; n = n.getNextSibling()) {
					if (n instanceof Element item) {
						out.add(item.getTextContent().trim());
					}
				}
			}
		}
		return out;
	}

	private static String get(List<String> l, int i, String def) {
		return i < l.size() && !l.get(i).isEmpty() ? l.get(i) : def;
	}

	private static String bool(String s) {
		return "true".equalsIgnoreCase(s) ? "True" : "False";
	}

	private static String fmt(double v) {
		return Double.toString(v);
	}

	private static String esc(String s) {
		return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;");
	}
}
