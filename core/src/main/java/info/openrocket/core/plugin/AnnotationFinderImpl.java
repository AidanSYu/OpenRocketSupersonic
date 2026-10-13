package info.openrocket.core.plugin;

import java.lang.annotation.Annotation;
import java.util.ArrayList;
import java.util.List;

import io.github.classgraph.ClassGraph;
import io.github.classgraph.ScanResult;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

/**
 * An AnnotationFinder that uses annotation-detector library to scan
 * the class path. Compatible with the JIJ loader.
 */
public class AnnotationFinderImpl implements AnnotationFinder {
	private static final Logger log = LoggerFactory.getLogger(AnnotationFinderImpl.class);

	@Override
	public List<Class<?>> findAnnotatedTypes(Class<? extends Annotation> annotation) {
		List<Class<?>> classes;
		try (ScanResult scanResult = new ClassGraph().enableAllInfo().scan()) {
			classes = new ArrayList<>(scanResult.getClassesWithAnnotation(annotation.getName()).loadClasses());
		} catch (Exception e) {
			// ClassGraph can fail to scan in JPMS test environments; return empty list
			// so the injector can still be created (plugin sets will be empty).
			log.warn("Could not scan the class path for classes annotated with " + annotation.getName() +
					"; no plugins of that kind will be loaded", e);
			classes = new ArrayList<>();
		}
		return classes;
	}
}
