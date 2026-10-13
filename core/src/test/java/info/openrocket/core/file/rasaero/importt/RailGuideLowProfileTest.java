package info.openrocket.core.file.rasaero.importt;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import info.openrocket.core.file.rasaero.RASAeroCommonConstants;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.RailButton;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.util.BaseTestCase;

/**
 * Low-profile RASAero rail guides carry no drag in the source file. The importer states that
 * explicitly with a zero CD override, so the imported drag does not depend on the rail button
 * drag model ignoring such buttons.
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
	public void lowProfileGuideHasZeroDrag() {
		RailButton button = importGuide(0.5, 0.2);
		assertEquals(0.2 / RASAeroCommonConstants.OPENROCKET_TO_RASAERO_LENGTH, button.getTotalHeight(), 1e-12,
				"the guide keeps its geometry for mass and placement");
		assertTrue(button.isCDOverridden());
		assertEquals(0.0, button.getOverrideCD(), 0.0);
	}

	@Test
	public void protrudingGuideUsesTheDragModel() {
		RailButton button = importGuide(0.5, 0.4);
		assertFalse(button.isCDOverridden());
	}
}
