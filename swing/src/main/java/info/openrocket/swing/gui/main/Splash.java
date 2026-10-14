package info.openrocket.swing.gui.main;

import java.awt.Color;
import java.awt.Font;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.SplashScreen;
import java.awt.font.GlyphVector;
import java.awt.geom.Rectangle2D;

import info.openrocket.core.util.BuildProperties;
import info.openrocket.core.util.ProductInfo;

/**
 * Helper methods for manipulating the Java runtime splash screen.
 * <p>
 * Notes:
 * SplashScreen.update() takes randomly between 4 and 500 ms to complete,
 * even after it has been called ~100 times (and therefore pre-compiled).
 * Therefore it cannot be relied upon to perform for example color fades.
 * Care should be taken to call update() only once or twice per second.
 * 
 * @author Sampo Niskanen <sampo.niskanen@iki.fi>
 */
public class Splash {
	
	// The right edge of the text base lines; the "OpenRocket" logo of the bitmap ends just above
	private static final int TEXT_POSITION_X = 617;
	private static final int PRODUCT_SUFFIX_POSITION_Y = 160;
	private static final int VERSION_POSITION_Y = 182;
	private static final int CREDIT_POSITION_Y = 200;
	private static final Font PRODUCT_SUFFIX_FONT = new Font(Font.SANS_SERIF, Font.BOLD | Font.ITALIC, 26);
	private static final Font VERSION_FONT = new Font(Font.SANS_SERIF, Font.PLAIN, 14);
	private static final Font CREDIT_FONT = new Font(Font.SANS_SERIF, Font.PLAIN, 11);
	private static final Color VERSION_COLOR = Color.WHITE;
	private static final String PRODUCT_SUFFIX = "Plus";
	
	
	/**
	 * Initialize the splash screen with additional information.  This method should
	 * be called as soon as reasonably possible during program startup.
	 * 
	 * @return	<code>true</code> if the splash screen could be successfully initialized
	 */
	public static boolean init() {
		// Get the splash screen
		SplashScreen s = getSplashScreen();
		if (s == null)
			return false;
		
		// Create graphics context and set antialiasing on
		Graphics2D g2 = s.createGraphics();
		g2.setRenderingHint(RenderingHints.KEY_STROKE_CONTROL,
				RenderingHints.VALUE_STROKE_NORMALIZE);
		g2.setRenderingHint(RenderingHints.KEY_RENDERING,
				RenderingHints.VALUE_RENDER_QUALITY);
		g2.setRenderingHint(RenderingHints.KEY_ANTIALIASING,
				RenderingHints.VALUE_ANTIALIAS_ON);
		
		// Draw the product name suffix, version number and upstream credit
		drawProductInfo(g2);
		
		// Update the splash screen
		s.update();
		return true;
	}
	
	
	
	private static void drawProductInfo(Graphics2D g2) {
		g2.setColor(VERSION_COLOR);
		drawRightAligned(g2, PRODUCT_SUFFIX_FONT, PRODUCT_SUFFIX, PRODUCT_SUFFIX_POSITION_Y);
		drawRightAligned(g2, VERSION_FONT, "Version " + BuildProperties.getVersion(), VERSION_POSITION_Y);
		drawRightAligned(g2, CREDIT_FONT, ProductInfo.UPSTREAM_CREDIT, CREDIT_POSITION_Y);
	}

	private static void drawRightAligned(Graphics2D g2, Font font, String text, int baseline) {
		GlyphVector gv = font.createGlyphVector(g2.getFontRenderContext(), text);
		Rectangle2D rect = gv.getVisualBounds();
		g2.drawGlyphVector(gv, (float) (TEXT_POSITION_X - rect.getWidth()), baseline);
	}
	
	
	/**
	 * Return the current splash screen or <code>null</code> if not available or already closed.
	 * This method catches the possible exceptions and returns null if they occur.
	 * 
	 * @return	the current (visible) splash screen, or <code>null</code>.
	 */
	public static SplashScreen getSplashScreen() {
		try {
			SplashScreen splash = SplashScreen.getSplashScreen();
			if (splash != null && splash.isVisible()) {
				return splash;
			} else {
				return null;
			}
		} catch (RuntimeException e) {
			return null;
		}
	}
	
	
	
}
