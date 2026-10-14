package info.openrocket.core.aerodynamics;

import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.rocketcomponent.RocketComponent;
import info.openrocket.core.util.BugException;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.CoordinateIF;
import info.openrocket.core.util.MathUtil;
import info.openrocket.core.util.ModID;
import info.openrocket.core.util.Monitorable;

public class AerodynamicForces implements Cloneable, Monitorable {

	/**
	 * The component this data is referring to. Used in analysis methods.
	 * A total value is indicated by the component being the Rocket component.
	 */
	private RocketComponent component = null;

	/** CP and CNa. */
	private CoordinateIF cpCNa = Coordinate.ZERO;

	/** Normal force coefficient. */
	private double CN = Double.NaN;

	/** Pitching moment coefficient, relative to the coordinate origin. */
	private double Cm = Double.NaN;

	/** Side force coefficient, Cy */
	private double Cside = Double.NaN;

	/** Yaw moment coefficient, Cn, relative to the coordinate origin. */
	private double Cyaw = Double.NaN;

	/** Roll moment coefficient, Cl, relative to the coordinate origin. */
	private double Croll = Double.NaN;

	/** Roll moment damping coefficient */
	private double CrollDamp = Double.NaN;

	/** Roll moment forcing coefficient */
	private double CrollForce = Double.NaN;

	/** Axial drag coefficient, CA */
	private double CDaxial = Double.NaN;

	/** Total drag force coefficient, parallel to the airflow. */
	private double CD = Double.NaN;

	/** Drag coefficient due to fore pressure drag. */
	private double pressureCD = Double.NaN;

	/** Drag coefficient due to base drag. */
	private double baseCD = Double.NaN;

	/** Drag coefficient due to friction drag. */
	private double frictionCD = Double.NaN;

	/** Drag coefficient from overrides */
	private double overrideCD = Double.NaN;

	private double pitchDampingMoment = Double.NaN;
	private double yawDampingMoment = Double.NaN;

	/**
	 * Pitch damping derivative Cmq = dCm / d(q d / 2V) about the pitch centre,
	 * per radian (strip theory with transonic augmentation on a total).
	 */
	private double cmq = 0;
	/** Pitch moment derivative due to alpha-dot, dCm / d(alpha-dot d / 2V). */
	private double cmAlphaDot = 0;

	/** Normal force coefficient acting on the forebody (nose and first calibers of body). */
	private double forebodyCN = Double.NaN;
	/** Axial position (from the rocket nose) at which the forebody normal force acts. */
	private double forebodyX = Double.NaN;

	/** Phase 11a: Magnus side force slope (per radian AoA, per unit non-dim roll rate). */
	private double cyPa = Double.NaN;

	/** Phase 11a: Magnus yaw moment slope (per radian AoA, per unit non-dim roll rate). */
	private double cnPa = Double.NaN;

	/** Modification ID; null after a change until {@link #getModID()} draws a new one. */
	private ModID modID = ModID.INVALID;

	private boolean axisymmetric = true;

	public boolean isAxisymmetric() {
		return this.axisymmetric;
	}

	public void setAxisymmetric(final boolean isSym) {
		if (this.axisymmetric == isSym)
			return;
		
		this.axisymmetric = isSym;
		modID = null;
	}

	/**
	 * gives a new component to be linked with
	 * changes it's modification id
	 * 
	 * @param component The rocket component
	 */
	public void setComponent(RocketComponent component) {
		if (this.component == component)
			return;
		
		this.component = component;
		modID = null;
	}

	/**
	 * 
	 * @return the actual component linked with this
	 */
	public RocketComponent getComponent() {
		return component;
	}

	/**
	 * set cpCNa as the moment defined by cp
	 */
	public void setCP(CoordinateIF cp) {
		CoordinateIF newCpCNa;
		if (MathUtil.equals(0, cp.getWeight())) {
			newCpCNa = Coordinate.ZERO;
		} else {
			newCpCNa = new Coordinate(cp.getX()*cp.getWeight(), cp.getY()*cp.getWeight(), cp.getZ()*cp.getWeight(), cp.getWeight());
		}
		
		if ((this.cpCNa != null) && this.cpCNa.equals(newCpCNa))
			return;
		
		this.cpCNa = newCpCNa;
		modID = null;
	}

	public CoordinateIF getCP() {
		if (MathUtil.equals(0, cpCNa.getWeight())) {
			return Coordinate.ZERO;
		} 
				
		return new Coordinate(cpCNa.getX() / cpCNa.getWeight(), cpCNa.getY() / cpCNa.getWeight(),
				cpCNa.getZ() / cpCNa.getWeight(), cpCNa.getWeight());
	}

	public void setCN(double cN) {
		if (CN == cN)
			return;
		
		CN = cN;
		modID = null;
	}

	public double getCN() {
		return CN;
	}

	public void setCm(double cm) {
		if (Cm == cm)
			return;
		
		Cm = cm;
		modID = null;
	}

	public double getCm() {
		return Cm;
	}

	public void setCside(double cside) {
		if (Cside == cside)
			return;
		
		Cside = cside;
		modID = null;
	}

	public double getCside() {
		return Cside;
	}

	public void setCyaw(double cyaw) {
		if (Cyaw == cyaw)
			return;
		
		Cyaw = cyaw;
		modID = null;
	}

	public double getCyaw() {
		return Cyaw;
	}

	public void setCroll(double croll) {
		if (Croll == croll)
			return;
		
		Croll = croll;
		modID = null;
	}

	public double getCroll() {
		return Croll;
	}

	public void setCrollDamp(double crollDamp) {
		if (CrollDamp == crollDamp)
			return;
		
		CrollDamp = crollDamp;
		modID = null;
	}

	public double getCrollDamp() {
		return CrollDamp;
	}

	public void setCrollForce(double crollForce) {
		if (CrollForce == crollForce)
			return;
		
		CrollForce = crollForce;
		modID = null;
	}

	public double getCrollForce() {
		return CrollForce;
	}

	public void setCDaxial(double cdaxial) {
		if (CDaxial == cdaxial)
			return;
		
		CDaxial = cdaxial;
		modID = null;
	}

	public double getCDaxial() {
		return CDaxial;
	}

	public void setCD(double cD) {
		if (CD == cD)
			return;
		
		CD = cD;
		modID = null;
	}

	/**
	 * Get the drag coefficient <b>per instance</b>.
	 * @return The drag coefficient.
	 */
	public double getCD() {
		if (component == null)
			return CD;
		if (component.isCDOverriddenByAncestor())
			return 0;
		if (component.isCDOverridden()) {
			return component.getOverrideCD();
		}
		return CD;
	}

	public double getCDTotal() {
		return getCD() * component.getInstanceCount();
	}

	public void setPressureCD(double pressureCD) {
		if (this.pressureCD == pressureCD)
			return;
		
		this.pressureCD = pressureCD;
		modID = null;
	}

	public double getPressureCD() {
		if (component == null)
			return pressureCD;
		if (component.isCDOverridden() ||
				component.isCDOverriddenByAncestor()) {
			return 0;
		}
		return pressureCD;
	}

	public void setBaseCD(double baseCD) {
		if (this.baseCD == baseCD)
			return;
		
		this.baseCD = baseCD;
		modID = null;
	}

	public double getBaseCD() {
		if (component == null)
			return baseCD;
		if (component.isCDOverridden() ||
				component.isCDOverriddenByAncestor()) {
			return 0;
		}
		return baseCD;
	}

	public void setFrictionCD(double frictionCD) {
		if (this.frictionCD == frictionCD)
			return;
		
		this.frictionCD = frictionCD;
		modID = null;
	}

	public double getFrictionCD() {
		if (component == null)
			return frictionCD;
		if (component.isCDOverridden() ||
				component.isCDOverriddenByAncestor()) {
			return 0;
		}
		return frictionCD;
	}

	public void setOverrideCD(double overrideCD) {
		if (this.overrideCD == overrideCD)
			return;
		
		this.overrideCD = overrideCD;
		modID = null;
	}

	public double getOverrideCD() {
		if (component == null)
			return overrideCD;
		if (!(component instanceof Rocket) &&
				(!component.isCDOverridden() ||
						component.isCDOverriddenByAncestor()))
			return 0;
		return overrideCD;
	}

	public void setPitchDampingMoment(double pitchDampingMoment) {
		if (this.pitchDampingMoment == pitchDampingMoment)
			return;
		
		this.pitchDampingMoment = pitchDampingMoment;
		modID = null;
	}

	public double getPitchDampingMoment() {
		return pitchDampingMoment;
	}

	public void setYawDampingMoment(double yawDampingMoment) {
		if (this.yawDampingMoment == yawDampingMoment)
			return;
		   
		this.yawDampingMoment = yawDampingMoment;
		modID = null;
	}

	public double getYawDampingMoment() {
		return yawDampingMoment;
	}

	public void setCmq(double cmq) {
		if (this.cmq == cmq) return;
		this.cmq = cmq;
		modID = null;
	}

	public double getCmq() { return cmq; }

	public void setCmAlphaDot(double cmAlphaDot) {
		if (this.cmAlphaDot == cmAlphaDot) return;
		this.cmAlphaDot = cmAlphaDot;
		modID = null;
	}

	public double getCmAlphaDot() { return cmAlphaDot; }

	/**
	 * Combined pitch damping derivative Cmq + Cm_alpha-dot (per radian of q d / 2V),
	 * the quantity measured by free-flight ranges and applied by the linear damping
	 * model. It is the derivative itself, not the damping moment at the current rate
	 * (see {@link #getPitchDampingMoment()} for that).
	 */
	public double getPitchDampingDerivative() {
		return cmq + cmAlphaDot;
	}

	/**
	 * Set the forebody normal force and the axial position at which it acts.
	 *
	 * @param cn normal force coefficient of the forebody
	 * @param x  axial position from the rocket nose (m)
	 */
	public void setForebodyNormalForce(double cn, double x) {
		if (this.forebodyCN == cn && this.forebodyX == x) return;
		this.forebodyCN = cn;
		this.forebodyX = x;
		modID = null;
	}

	/** @return the forebody normal force coefficient, or NaN if not computed. */
	public double getForebodyCN() { return forebodyCN; }

	/** @return the axial position of the forebody normal force (m), or NaN if not computed. */
	public double getForebodyX() { return forebodyX; }

	public void setCyPa(double cyPa) {
		if (this.cyPa == cyPa) return;
		this.cyPa = cyPa;
		modID = null;
	}

	public double getCyPa() { return cyPa; }

	public void setCnPa(double cnPa) {
		if (this.cnPa == cnPa) return;
		this.cnPa = cnPa;
		modID = null;
	}

	public double getCnPa() { return cnPa; }

	/**
	 * Reset all values to null/NaN.
	 */
	public void reset() {
		setComponent(null);

		setCP(null);
		setCN(Double.NaN);
		setCm(Double.NaN);
		setCside(Double.NaN);
		setCyaw(Double.NaN);
		setCroll(Double.NaN);
		setCrollDamp(Double.NaN);
		setCrollForce(Double.NaN);
		setCDaxial(Double.NaN);
		setCD(Double.NaN);
		setPitchDampingMoment(Double.NaN);
		setYawDampingMoment(Double.NaN);
		setCmq(Double.NaN);
		setCmAlphaDot(Double.NaN);
		setCyPa(Double.NaN);
		setCnPa(Double.NaN);
		setForebodyNormalForce(Double.NaN, Double.NaN);
	}

	/**
	 * Zero all values to 0 / Coordinate.NUL. Component is left as it was.
	 */
	public AerodynamicForces zero() {
		// component untouched

		setAxisymmetric(true);
		setCP(Coordinate.NUL);
		setCN(0);
		setCm(0);
		setCside(0);
		setCyaw(0);
		setCroll(0);
		setCrollDamp(0);
		setCrollForce(0);
		setCDaxial(0);
		setCD(0);
		setPitchDampingMoment(0);
		setYawDampingMoment(0);
		setCmq(0);
		setCmAlphaDot(0);
		setCyPa(0);
		setCnPa(0);
		setForebodyNormalForce(0, 0);

		return this;
	}

	@Override
	public AerodynamicForces clone() {
		// A clone shares the original's modification ID, so draw a pending one first
		getModID();
		try {
			return (AerodynamicForces) super.clone();
		} catch (CloneNotSupportedException e) {
			throw new BugException("CloneNotSupportedException?!?");
		}
	}

	@Override
	public boolean equals(Object obj) {
		if (this == obj)
			return true;
		if (!(obj instanceof AerodynamicForces))
			return false;
		AerodynamicForces other = (AerodynamicForces) obj;

		return (MathUtil.equals(this.getCN(), other.getCN()) &&
				MathUtil.equals(this.getCm(), other.getCm()) &&
				MathUtil.equals(this.getCside(), other.getCside()) &&
				MathUtil.equals(this.getCyaw(), other.getCyaw()) &&
				MathUtil.equals(this.getCroll(), other.getCroll()) &&
				MathUtil.equals(this.getCrollDamp(), other.getCrollDamp()) &&
				MathUtil.equals(this.getCrollForce(), other.getCrollForce()) &&
				MathUtil.equals(this.getCDaxial(), other.getCDaxial()) &&
				MathUtil.equals(this.getCD(), other.getCD()) &&
				MathUtil.equals(this.getPressureCD(), other.getPressureCD()) &&
				MathUtil.equals(this.getBaseCD(), other.getBaseCD()) &&
				MathUtil.equals(this.getFrictionCD(), other.getFrictionCD()) &&
				MathUtil.equals(this.getPitchDampingMoment(), other.getPitchDampingMoment()) &&
				MathUtil.equals(this.getYawDampingMoment(), other.getYawDampingMoment()) &&
				this.getCP().equals(other.getCP()));
	}

	@Override
	public int hashCode() {
		return (int) (1000 * (this.getCD() + this.getCDaxial() + this.getCP().getWeight())) + this.getCP().hashCode();
	}

	@Override
	public String toString() {
		String text = "AerodynamicForces[";

		if (getComponent() != null)
			text += "component:" + getComponent() + ",";
		if (getCP() != null)
			text += "cp:" + getCP() + ",";
		if (!Double.isNaN(getCN()))
			text += "CN:" + getCN() + ",";
		if (!Double.isNaN(getCm()))
			text += "Cm:" + getCm() + ",";

		if (!Double.isNaN(getCside()))
			text += "Cside:" + getCside() + ",";
		if (!Double.isNaN(getCyaw()))
			text += "Cyaw:" + getCyaw() + ",";

		if (!Double.isNaN(getCroll()))
			text += "Croll:" + getCroll() + ",";
		if (!Double.isNaN(getCDaxial()))
			text += "CDaxial:" + getCDaxial() + ",";

		if (!Double.isNaN(getCD()))
			text += "CD:" + getCD() + ",";

		if (text.charAt(text.length() - 1) == ',')
			text = text.substring(0, text.length() - 1);

		text += "]";
		return text;
	}

	/**
	 * The modification ID; a new one after every change. It is drawn lazily: the setters
	 * only mark it stale, because the aerodynamic calculation sets each coefficient of many
	 * force objects every evaluation and the IDs are rarely asked for.
	 */
	@Override
	public ModID getModID() {
		if (modID == null) {
			modID = new ModID();
		}
		return modID;
	}

	public AerodynamicForces merge(AerodynamicForces other) {
		this.cpCNa = cpCNa.add(other.cpCNa);
		this.CN = CN + other.getCN();
		this.Cm = Cm + other.getCm();
		this.Cside = Cside + other.getCside();
		this.Cyaw = Cyaw + other.getCyaw();
		this.Croll = Croll + other.getCroll();
		this.CrollDamp = CrollDamp + other.getCrollDamp();
		this.CrollForce = CrollForce + other.getCrollForce();

		modID = null;

		return this;
	}

}
