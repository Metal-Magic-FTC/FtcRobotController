package org.firstinspires.ftc.teamcode.biobuzz.comp1.turret;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry;

/**
 * Which part of the RED HIVE the turret aims at, shared by TurretAimGoal and the autos.
 *   robot in the BOTTOM half of the field (Y < 72, audience side) -> BOTTOM (audience) cell
 *   robot in the TOP half (Y > 72)                                -> TOP (scoring) cell
 * The robot must cross the half line by SWITCH_HYSTERESIS_IN before the target switches, so it does not flip-flop.
 * (The switching logic lives in HiveGoal, shared with BlueHiveGoal. HALF_LINE_Y / SWITCH_HYSTERESIS_IN come from it.)
 */
public class RedHiveGoal extends HiveGoal {

    /**
     * Aim at the CENTER of each cell: X = HIVE center line (59.25), Y = 72 -/+ 15.4 (56.6 bottom, 87.4 top).
     * (Was the CAD point 57.8, 54.2 / 89.8 for a while.)
     */
    public static final double GOAL_X = HiveTagGeometry.RED_HIVE_X_IN;
    public static final double CELL_OFFSET_Y = 15.4;
    /**
     * Bottom (audience) cell, tags 34-37: aim point nudged this far to the RIGHT as seen from the red drivers
     * (toward the audience, -Y). Bigger = further right; negative = left.
     */
    public static final double BOTTOM_CELL_RIGHT_SHIFT_IN = 0.0; // was 2.0 - moved back to the cell center
    public static final double GOAL_BOTTOM_Y = HALF_LINE_Y - CELL_OFFSET_Y - BOTTOM_CELL_RIGHT_SHIFT_IN; // 56.6
    public static final double GOAL_TOP_Y = HALF_LINE_Y + CELL_OFFSET_Y;

    public RedHiveGoal(double startY) {
        super("RED", GOAL_X, GOAL_BOTTOM_Y, GOAL_TOP_Y, startY);
    }
}
