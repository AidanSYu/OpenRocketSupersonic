import java.util.ServiceLoader;

import javax.script.ScriptEngine;

import info.openrocket.core.scripting.ScriptEngineManagerRedux;

/**
 * Smoke test of the released (shaded) jar, run by the {@code smokeTestShadowJar} Gradle task as a
 * single-file program on the jar's class path. The unit tests run against the module class
 * directories and never see the jar, so a resource lost when the shadow jar merges its inputs
 * (a META-INF/services entry, a notice file) passes them; this checks the jar itself.
 */
public class ShadowJarSmoke {

	public static void main(String[] args) throws Exception {
		// A simulation script's regular expression needs graal-js's regex Truffle language, which
		// is registered in a service file that the shadow jar once dropped
		ScriptEngine js = new ScriptEngineManagerRedux().getEngineByName("JavaScript");
		check(js != null, "no JavaScript engine");
		Object group = js.eval("/a(b+)c/.exec('xabbbcx')[1]");
		check("bbb".equals(String.valueOf(group)), "JavaScript regex gave " + group);

		// Every service file must resolve to loadable providers
		for (String name : new String[] { "java.sql.Driver", "org.slf4j.spi.SLF4JServiceProvider" }) {
			Class<?> type = Class.forName(name);
			int n = 0;
			for (Object provider : ServiceLoader.load(type)) {
				n++;
			}
			check(n > 0, "no provider of " + name);
		}

		for (String resource : new String[] { "LICENSE.TXT", "THIRD_PARTY_NOTICES.txt", "META-INF/NOTICE" }) {
			check(ShadowJarSmoke.class.getClassLoader().getResource(resource) != null, "missing " + resource);
		}
		System.out.println("shadow jar smoke test passed");
	}

	private static void check(boolean condition, String message) {
		if (!condition) {
			throw new IllegalStateException(message);
		}
	}
}
