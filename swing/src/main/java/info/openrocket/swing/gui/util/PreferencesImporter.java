package info.openrocket.swing.gui.util;

import info.openrocket.core.l10n.Translator;
import info.openrocket.core.startup.Application;
import info.openrocket.core.util.ProductInfo;

import org.slf4j.Logger;
import org.slf4j.LoggerFactory;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.Node;
import org.w3c.dom.NodeList;
import org.xml.sax.SAXException;

import javax.swing.JFileChooser;
import javax.xml.XMLConstants;
import javax.xml.parsers.DocumentBuilderFactory;
import javax.xml.parsers.ParserConfigurationException;
import javax.xml.transform.OutputKeys;
import javax.xml.transform.Transformer;
import javax.xml.transform.TransformerException;
import javax.xml.transform.TransformerFactory;
import javax.xml.transform.dom.DOMSource;
import javax.xml.transform.stream.StreamResult;
import java.awt.Window;
import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.nio.file.Files;
import java.util.prefs.InvalidPreferencesFormatException;
import java.util.prefs.Preferences;

public abstract class PreferencesImporter {
    private static final Translator trans = Application.getTranslator();
    private static final Logger log = LoggerFactory.getLogger(PreferencesImporter.class);

    /**
     * Import the preferences by first showing a file chooser dialog to locate the preferences file.
     * @param parent The parent window for the file chooser dialog.
     * @return true if the preferences were imported successfully, false otherwise.
     */
    public static boolean importPreferences(Window parent) {
        final JFileChooser chooser = new JFileChooser();
        chooser.setDialogTitle(trans.get("PreferencesImporter.chooser.title"));
        chooser.setCurrentDirectory(Application.getPreferences().getDefaultDirectory());
        chooser.setFileFilter(FileHelper.XML_FILTER);
        chooser.setAcceptAllFileFilterUsed(false);

        int returnVal = chooser.showOpenDialog(parent);
        if (returnVal != JFileChooser.APPROVE_OPTION) {
            log.info("Cancelled import of preferences.");
            return false;
        }

        Application.getPreferences().setDefaultDirectory(chooser.getCurrentDirectory());

        File importFile = chooser.getSelectedFile();
        return importPreferences(importFile);
    }

    /**
     * Import preferences from an XML file.
     * @param importFile The XML file to import preferences from.
     * @return true if the preferences were imported successfully, false otherwise.
     */
    public static boolean importPreferences(File importFile) {
        String nodeName = ((SwingPreferences) Application.getPreferences()).getNodename();
        try (InputStream is = new ByteArrayInputStream(
                retargetUpstreamNode(Files.readAllBytes(importFile.toPath()), nodeName))) {
            Preferences.importPreferences(is);

            // Ensure units are updated
            ((SwingPreferences) Application.getPreferences()).loadDefaultUnits();

            log.info("Preferences imported successfully.");
            return true;
        } catch (IOException | InvalidPreferencesFormatException e) {
            log.warn("Error while importing preferences: " + e.getMessage());
        }
        return false;
    }

    /**
     * Java preferences exports name their root node explicitly, so importing a file exported by upstream OpenRocket
     * (root node "OpenRocket") would silently overwrite the preferences of an upstream installation instead of
     * this one. This rewrites such a top-level node to the given node name; other nodes are left untouched.
     * @param xml the exported preferences XML
     * @param targetNodeName the name of the preferences node of this application
     * @return the (possibly rewritten) preferences XML
     * @throws IOException if the XML could not be parsed or written
     */
    static byte[] retargetUpstreamNode(byte[] xml, String targetNodeName) throws IOException {
        try {
            DocumentBuilderFactory factory = DocumentBuilderFactory.newInstance();
            factory.setFeature(XMLConstants.FEATURE_SECURE_PROCESSING, true);
            factory.setFeature("http://apache.org/xml/features/nonvalidating/load-external-dtd", false);
            factory.setExpandEntityReferences(false);
            Document doc = factory.newDocumentBuilder().parse(new ByteArrayInputStream(xml));

            boolean renamed = false;
            NodeList roots = doc.getDocumentElement().getElementsByTagName("root");
            for (int i = 0; i < roots.getLength(); i++) {
                NodeList children = roots.item(i).getChildNodes();
                for (int j = 0; j < children.getLength(); j++) {
                    Node child = children.item(j);
                    if (child instanceof Element element && "node".equals(element.getTagName())
                            && ProductInfo.UPSTREAM_NAME.equals(element.getAttribute("name"))) {
                        element.setAttribute("name", targetNodeName);
                        renamed = true;
                    }
                }
            }
            if (!renamed) {
                return xml;
            }
            log.info("Importing upstream OpenRocket preferences into node '{}'", targetNodeName);

            Transformer transformer = TransformerFactory.newInstance().newTransformer();
            transformer.setOutputProperty(OutputKeys.DOCTYPE_SYSTEM, "http://java.sun.com/dtd/preferences.dtd");
            transformer.setOutputProperty(OutputKeys.STANDALONE, "no");
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            transformer.transform(new DOMSource(doc), new StreamResult(out));
            return out.toByteArray();
        } catch (ParserConfigurationException | SAXException | TransformerException e) {
            throw new IOException("Invalid preferences file: " + e.getMessage(), e);
        }
    }
}
