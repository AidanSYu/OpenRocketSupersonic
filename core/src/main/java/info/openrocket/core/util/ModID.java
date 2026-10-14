package info.openrocket.core.util;

import java.util.concurrent.atomic.AtomicInteger;

public class ModID implements Comparable {

	/**
	 * Number of IDs a thread reserves from the global counter at a time. Simulations create
	 * modification IDs at a high rate (every setter of the flight status, flight conditions,
	 * aerodynamic forces and data branches); drawing each one from a single shared counter made
	 * concurrently running simulations contend on that counter's cache line.
	 */
	private static final int BLOCK_SIZE = 1 << 12;

	private static final AtomicInteger nextBlock = new AtomicInteger(1);

	/** Per thread: {next ID, end of the reserved block (exclusive)} */
	private static final ThreadLocal<int[]> block = ThreadLocal.withInitial(() -> new int[2]);

	private final int id;
	/**
	 * Return a positive integer ID unique during this program execution.
	 * <p>
	 * The following is guaranteed of the returned ID values:
	 * <ul>
	 * <li>The value is unique during this program execution
	 * <li>The value is positive
	 * <li>The values created by one thread are monotonically increasing
	 * </ul>
	 * <p>
	 * This method is thread-safe and fast: each thread draws its IDs from a block it reserves
	 * from a global counter, so IDs created by different threads are unique but not ordered
	 * with respect to each other. (Modification IDs are only ever compared for identity.)
	 *
	 * @return a positive integer ID unique in this program execution.
	 */
	public ModID() {
		int[] b = block.get();
		if (b[0] == b[1]) {
			int start = nextBlock.getAndAdd(BLOCK_SIZE);
			b[0] = start;
			b[1] = start + BLOCK_SIZE;
		}
		id = b[0]++;
	}

	// There are a few places in the code that want a constant or invalid ModID value; see Barrowman.java
	private ModID(int val) {
		id = val;
	}
	public static final ModID ZERO = new ModID(0);
	public static final ModID INVALID = new ModID(-1);

	public int toInt() {
		return id;
	}

	public String toString() {
		return String.valueOf(id);
	}

	public int compareTo(Object o) {
		return id - ((ModID) o).id;
	}
}
