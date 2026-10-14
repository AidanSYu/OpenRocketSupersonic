package info.openrocket.core.communication;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;

import info.openrocket.core.communication.UpdateInfoRetriever.ReleaseStatus;
import info.openrocket.core.communication.UpdateInfoRetriever.UpdateInfoFetcher;
import info.openrocket.core.communication.UpdateInfoRetriever.UpdateInfoFetcher.UpdateCheckerException;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.BuildProperties;
import info.openrocket.core.util.ProductInfo;

/**
 * The update checker of OpenRocket Plus must only look at this fork's releases, compare fork
 * versions correctly and never offer an upstream OpenRocket release.
 */
public class ForkUpdateCheckTest extends BaseTestCase {

	private static JsonObject release(String tag) {
		JsonObject obj = new JsonObject();
		obj.addProperty("tag_name", tag);
		obj.addProperty("body", "notes");
		obj.addProperty("html_url", "localhost");
		obj.add("assets", new JsonArray());
		return obj;
	}

	private static JsonArray releases(String... tags) {
		JsonArray arr = new JsonArray();
		for (String tag : tags) {
			arr.add(release(tag));
		}
		return arr;
	}

	@Test
	public void testUpdateUrlPointsToForkRepository() {
		assertEquals("https://api.github.com/repos/" + ProductInfo.GITHUB_REPOSITORY + "/releases",
				Communicator.UPDATE_URL);
		assertEquals(Communicator.UPDATE_URL + "/latest", Communicator.UPDATE_URL_LATEST);
		assertFalse(Communicator.UPDATE_URL.contains("openrocket/openrocket"));
	}

	@Test
	public void testUpstreamReleasesAreNeverSelected() throws UpdateCheckerException {
		JsonArray arr = releases("release-24.12", "plus-1.0.0-beta.1", "release-99.01", "plus-1.0.0-beta.2",
				"plus-0.9.0");
		ReleaseInfo latest = UpdateInfoFetcher.selectLatestRelease(arr, false);
		assertEquals("plus-1.0.0-beta.2", latest.getTagName());
		assertEquals("1.0.0-beta.2", latest.getReleaseName());

		// Only official releases: the beta releases are skipped, upstream 99.01 still is not offered
		latest = UpdateInfoFetcher.selectLatestRelease(arr, true);
		assertEquals("0.9.0", latest.getReleaseName());
	}

	@Test
	public void testOnlyUpstreamReleasesGivesNoUpdate() {
		assertThrows(UpdateCheckerException.class,
				() -> UpdateInfoFetcher.selectLatestRelease(releases("release-24.12", "release-99.01"), false));
		assertThrows(UpdateCheckerException.class,
				() -> UpdateInfoFetcher.selectLatestRelease(new JsonArray(), false));
		assertThrows(UpdateCheckerException.class,
				() -> UpdateInfoFetcher.selectLatestRelease(null, false));
	}

	/**
	 * While the fork has only pre-releases (a beta series), GitHub answers '/releases/latest' with 404. The check
	 * must then use the '/releases' page alone and offer the newest beta, not fail with the 404.
	 */
	@Test
	public void testMissingLatestFullReleaseFallsBackToReleaseList() throws UpdateCheckerException {
		String relUrl = "https://api.github.com/repos/x/y/releases";
		String latestUrl = relUrl + "/latest";
		String page = releases("plus-1.0.0-beta.1", "plus-1.0.0-beta.2").toString();
		JsonArray arr = UpdateInfoFetcher.retrieveAllReleaseObjects(url -> {
			if (url.equals(latestUrl)) {
				throw new Exception("Bad response code from server: 404");
			}
			return page;
		}, relUrl, latestUrl);
		assertEquals(2, arr.size());
		assertEquals("1.0.0-beta.2", UpdateInfoFetcher.selectLatestRelease(arr, false).getReleaseName());

		// The release list itself failing is still an error
		assertThrows(UpdateCheckerException.class, () -> UpdateInfoFetcher.retrieveAllReleaseObjects(url -> {
			throw new Exception("Bad response code from server: 500");
		}, relUrl, latestUrl));
	}

	@Test
	public void testForkVersionComparison() throws UpdateCheckerException {
		assertEquals(ReleaseStatus.OLDER, UpdateInfoFetcher.compareLatest("1.0.0-beta.1", "1.0.0-beta.2"));
		assertEquals(ReleaseStatus.OLDER, UpdateInfoFetcher.compareLatest("1.0.0-beta.2", "1.0.0"));
		assertEquals(ReleaseStatus.OLDER, UpdateInfoFetcher.compareLatest("1.0.0-beta.1", "1.0.0-RC.1"));
		assertEquals(ReleaseStatus.OLDER, UpdateInfoFetcher.compareLatest("1.0.0", "1.0.1"));
		assertEquals(ReleaseStatus.NEWER, UpdateInfoFetcher.compareLatest("1.0.0", "1.0.0-beta.1"));
		assertEquals(ReleaseStatus.NEWER, UpdateInfoFetcher.compareLatest("1.1.0", "1.0.9"));
		assertEquals(ReleaseStatus.LATEST, UpdateInfoFetcher.compareLatest("1.0.0-beta.1", "1.0.0-beta.1"));
	}

	@Test
	public void testBuildVersionIsAComparableForkVersion() throws UpdateCheckerException {
		String version = BuildProperties.getVersion();
		assertTrue(version.matches("\\d+\\.\\d+\\.\\d+([.-](alpha|beta|RC)\\.\\d+)?([.-]SNAPSHOT)?"),
				"Fork version should be <major>.<minor>.<patch>[-beta.N], got " + version);
		assertEquals(ReleaseStatus.LATEST, UpdateInfoFetcher.compareLatest(version, version));
	}
}
