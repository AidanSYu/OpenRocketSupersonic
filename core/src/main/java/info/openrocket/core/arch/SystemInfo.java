package info.openrocket.core.arch;

import java.io.File;
import java.util.Locale;

import info.openrocket.core.util.BugException;
import info.openrocket.core.util.FileUtils;
import info.openrocket.core.util.ProductInfo;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

public class SystemInfo {
	private static final Logger log = LoggerFactory.getLogger(SystemInfo.class);

	/**
	 * Enumeration of supported operating systems.
	 * 
	 * @see <a href="http://lopica.sourceforge.net/os.html">JNLP os and arch Value
	 *      Collection</a>
	 * @author Sampo Niskanen <sampo.niskanen@iki.fi>
	 */
	public enum Platform {
		WINDOWS,
		MAC_OS,
		UNIX
	}

	/**
	 * Return the current operating system.
	 * 
	 * @return the operating system of the current system.
	 */
	public static Platform getPlatform() {
		String os = System.getProperty("os.name").toLowerCase(Locale.ENGLISH);

		if (os.contains("win")) {
			return Platform.WINDOWS;
		} else if (os.contains("mac")) {
			return Platform.MAC_OS;
		} else {
			/*
			 * Assume UNIX otherwise, e.g. "Linux", "Solaris", "AIX" etc.
			 */
			return Platform.UNIX;
		}
	}

	/**
	 * Returns true if the OpenRocket is running a confined manner that may
	 * require alternative behaviors and experiences.
	 * 
	 * Note: future versions may return further confinement information and
	 * this interface is subject to change.
	 * 
	 * @return true if the system is running in a confined manner, false
	 *         otherwise
	 */
	public static boolean isConfined() {
		return switch (getPlatform()) {
			case UNIX -> (System.getenv("SNAP_VERSION") != null);
			default -> false;
		};
	}

	/**
	 * Return the application data directory of this user. The location depends
	 * on the current platform.
	 * <p>
	 * The directory will not be created by this method.
	 * 
	 * The directory is specific to OpenRocket Plus so that it does not share motors, components or
	 * caches with an upstream OpenRocket installation.
	 *
	 * @return the application directory for OpenRocket Plus
	 */
	public static File getUserApplicationDirectory() {
		final String homeDir = System.getProperty("user.home");
		final File dir;

		switch (getPlatform()) {
			case WINDOWS:
				String appdata = System.getenv("APPDATA");
				if (appdata != null) {
					dir = new File(appdata, ProductInfo.SHORT_NAME + "/");
				} else {
					dir = new File(homeDir, ProductInfo.SHORT_NAME + "/");
				}
				break;

			case MAC_OS:
				dir = new File(homeDir, "Library/Application Support/" + ProductInfo.SHORT_NAME + "/");
				break;

			case UNIX:
				dir = new File(homeDir, ProductInfo.UNIX_DIRECTORY_NAME + "/");
				break;

			default:
				throw new BugException("Not implemented for platform " + getPlatform());
		}

		return dir;
	}

	/**
	 * Return the directory used by OpenRocket to store application libraries (e.g. motor database).
	 * @return the OpenRocket library directory
	 */
	public static File getOpenRocketLibraryDirectory() {
		File dir = new File(getUserApplicationDirectory(), "libraries");
		try {
			return FileUtils.makeDirectoryIfNotExists(dir);
		} catch (Exception e) {
			log.warn("Could not create library directory: {}", dir.getAbsolutePath(), e);
			return null;
		}
	}

	/**
	 * Return the directory used by OpenRocket to store motor libraries.
	 * @return the OpenRocket motor library directory
	 */
	public static File getOpenRocketMotorLibraryDirectory() {
		File dir = new File(getOpenRocketLibraryDirectory(), "motors");
		try {
			return FileUtils.makeDirectoryIfNotExists(dir);
		} catch (Exception e) {
			log.warn("Could not create motor library directory: {}", dir.getAbsolutePath(), e);
			return null;
		}
	}
}
