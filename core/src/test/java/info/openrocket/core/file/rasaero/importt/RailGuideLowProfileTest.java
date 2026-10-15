package info.openrocket.core.file.rasaero.importt;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import org.junit.jupiter.api.Test;

import info.openrocket.core.file.rasaero.RASAeroCommonConstants;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.RailButton;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.util.BaseTestCase;

/**
 * Low-profile RASAero rail guides (height/diameter below about 0.55) used to be imported with a
 * zero CD override, on an untested claim that RASAero gives them no drag. The RASAero manual
 * describes a single rail-guide drag model, so the override was removed: every imported guide
 * uses OpenRocket's rail-button drag model. A comparison against RASAero II output will show
 * whether RASAero itself treats low guides differently.
 */
public class RailGuideLowProfileTest extends BaseTestCase {

	private static RailButton importGuide(double diameterInches, double heightInches) {
		Rocket rocket = new Rocket();
		AxialStage stage = new AxialStage();
		rocket.addChild(stage);
		BodyTube tube = new BodyTube(1.0, 0.05, 0.002);
		stage.addChild(tube);
		RailGuideHandler.addRailGuide(tube, diameterInches, heightInches);
		return (RailButton) tube.getChild(0);
	}

	@Test
	public void lowProfileGuideUsesTheDragModel() {
		RailButton button = importGuide(0.5, 0.2);
		assertEquals(0.2 / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH, button.getTotalHeight(), 1e-12,
				"the guide keeps its geometry");
		assertFalse(button.isCDOverridden(), "no zero-drag override for low-profile guides");
	}

	@Test
	public void proteus6SizedGuideUsesTheDragModel() {
		// The only SimVReal guide below the old 0.55 threshold: Proteus 6, 1.5 in x 0.7 in.
		assertFalse(importGuide(1.5, 0.7).isCDOverridden());
	}

	@Test
	public void protrudingGuideUsesTheDragModel() {
		RailButton button = importGuide(0.5, 0.4);
		assertFalse(button.isCDOverridden());
	}
}
