package org.firstinspires.ftc.teamcode.biobuzz.comp1.turret;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry;

/**
 * Which part of the BLUE HIVE the turret aims at: RedHiveGoal mirrored across the field's center line (X = 72).
 * Mirroring flips X only, so the cell choice is the same as red:
 *   robot in the BOTTOM half of the field (Y < 72, audience side) -> BOTTOM (audience) cell
 *   robot in the TOP half (Y > 72)                                -> TOP (scoring) cell
 */
public class BlueHiveGoal extends HiveGoal {

    /** Aim at the CENTER of each cell: X = blue HIVE center line (84.75), Y = 72 -/+ 15.4 (56.6 bottom, 87.4 top). */
    public static final double GOAL_X = HiveTagGeometry.BLUE_HIVE_X_IN;
    public static final double CELL_OFFSET_Y = RedHiveGoal.CELL_OFFSET_Y;
    /**
     * Bottom (audience) cell: aim point nudged this far to the RIGHT as seen from the BLUE drivers. The blue drivers
     * face the other way, so their right is +Y (away from the audience). Bigger = further right; negative = left.
     */
    public static final double BOTTOM_CELL_RIGHT_SHIFT_IN = 0.0;
    public static final double GOAL_BOTTOM_Y = HALF_LINE_Y - CELL_OFFSET_Y + BOTTOM_CELL_RIGHT_SHIFT_IN; // 56.6
    public static final double GOAL_TOP_Y = HALF_LINE_Y + CELL_OFFSET_Y;

    public BlueHiveGoal(double startY) {
        super("BLUE", GOAL_X, GOAL_BOTTOM_Y, GOAL_TOP_Y, startY);
    }
}
