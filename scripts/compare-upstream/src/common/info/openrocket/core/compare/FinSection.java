package info.openrocket.core.compare;

/**
 * A fin cross-section as an OpenRocket Plus benchmark test states it: the cross-section kind by
 * its OpenRocket Plus name (SQUARE, ROUNDED, AIRFOIL or HEXAGONAL), the fin thickness, and the
 * edge details only OpenRocket Plus can represent (NaN = not set by the test).
 * {@link AeroCompat#applyFin} applies it: exactly on OpenRocket Plus, as the chosen stock option
 * on stock OpenRocket.
 */
public final class FinSection {

	public final String kind;
	public final double thickness;
	public final double leadingEdgeBevel;
	public final double trailingEdgeBevel;
	public final double trailingEdgeThickness;
	public final double leadingEdgeRadius;

	public FinSection(String kind, double thickness, double leadingEdgeBevel, double trailingEdgeBevel,
			double trailingEdgeThickness, double leadingEdgeRadius) {
		this.kind = kind;
		this.thickness = thickness;
		this.leadingEdgeBevel = leadingEdgeBevel;
		this.trailingEdgeBevel = trailingEdgeBevel;
		this.trailingEdgeThickness = trailingEdgeThickness;
		this.leadingEdgeRadius = leadingEdgeRadius;
	}

	/** A plain section of one of the kinds both programs have (SQUARE, ROUNDED, AIRFOIL) or HEXAGONAL with default edges. */
	public static FinSection of(String kind, double thickness) {
		return new FinSection(kind, thickness, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
	}

	/** True when stock OpenRocket cannot represent this section as stated. */
	public boolean needsOrpFeatures() {
		return "HEXAGONAL".equals(kind) || !Double.isNaN(leadingEdgeBevel) || !Double.isNaN(trailingEdgeBevel)
				|| !Double.isNaN(trailingEdgeThickness) || !Double.isNaN(leadingEdgeRadius);
	}

	@Override
	public String toString() {
		StringBuilder s = new StringBuilder(kind).append(" t=").append(thickness);
		if (!Double.isNaN(leadingEdgeBevel)) {
			s.append(" LEbevel=").append(leadingEdgeBevel);
		}
		if (!Double.isNaN(trailingEdgeBevel)) {
			s.append(" TEbevel=").append(trailingEdgeBevel);
		}
		if (!Double.isNaN(trailingEdgeThickness)) {
			s.append(" TEthick=").append(trailingEdgeThickness);
		}
		if (!Double.isNaN(leadingEdgeRadius)) {
			s.append(" LEradius=").append(leadingEdgeRadius);
		}
		return s.toString();
	}
}
