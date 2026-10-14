package info.openrocket.core.util;

/**
 * Identity of this distribution, "OpenRocket Plus", a fork of OpenRocket.
 * <p>
 * Everything that would otherwise collide with an upstream OpenRocket installation on the same
 * machine (preferences node, per-user data directory, release feed) is derived from these
 * constants, so both applications can be installed and used side by side. The .ork file format
 * and the Java package names are intentionally shared with upstream.
 */
public final class ProductInfo {

	/** User-visible product name. */
	public static final String PRODUCT_NAME = "OpenRocket Plus";

	/** Name of the upstream project this distribution is based on. */
	public static final String UPSTREAM_NAME = "OpenRocket";

	/** Upstream project page. */
	public static final String UPSTREAM_URL = "https://openrocket.info/";

	/** One-line credit to upstream, shown in the about dialog and splash screen. */
	public static final String UPSTREAM_CREDIT = "Based on OpenRocket (openrocket.info), GPLv3";

	/** Name without spaces, used for the preferences node and per-user data directories. */
	public static final String SHORT_NAME = "OpenRocketPlus";

	/** Directory name used for per-user data on Unix-like systems. */
	public static final String UNIX_DIRECTORY_NAME = ".openrocketplus";

	/** Root node name in the Java user preferences store. */
	public static final String PREFERENCES_NODE = SHORT_NAME;

	/**
	 * GitHub "owner/repository" that publishes the releases of this distribution.
	 * <p>
	 * OWNER DECISION PENDING: the public repository name for OpenRocket Plus is not decided yet. This is the
	 * single place in the code to set it: the update checker (release feed), the bug-report and issue links, the
	 * about and license dialogs and the jar manifest URL (build.gradle reads it from this file) all derive from
	 * it. The update checker only accepts releases from this repository tagged {@code plus-<version>}, so it can
	 * never point at upstream OpenRocket. When the name is decided, also update the non-code copies: README.md,
	 * SUPPORT.md, CONTRIBUTING.md, CITATION.cff, snap/snapcraft.yaml and install4j/plus-1.x (publisherWeb).
	 */
	public static final String GITHUB_REPOSITORY = "AidanSYu/openrocketsupersonic";

	/** Project page of this distribution. */
	public static final String PROJECT_URL = "https://github.com/" + GITHUB_REPOSITORY;

	/** Maintainer contact for bug reports that cannot be filed on the project page. */
	public static final String CONTACT_EMAIL = "asy22@duke.edu";

	/** Page for reporting issues with this distribution. */
	public static final String NEW_ISSUE_URL = PROJECT_URL + "/issues/new";

	/**
	 * Release-tag pre-tag of this distribution. Releases are tagged {@code plus-<version>}
	 * (e.g. {@code plus-1.0.0-beta.1}); the update checker ignores every other tag, so it can
	 * never offer an upstream OpenRocket release.
	 */
	public static final String RELEASE_PRE_TAG = "plus";

	private ProductInfo() {
	}
}
