package org.firstinspires.ftc.teamcode.biobuzz.comp1.turret;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry;

/**
 * Which part of the BLUE HIVE the turret aims at - the blue twin of RedHiveGoal, same cells, only the HIVE x changes
 * (red 59.25 -> blue 84.75, i.e. the mirror across x = 72).
 *   robot in the BOTTOM half of the field (Y < 72, audience side) -> BOTTOM (audience) cell
 *   robot in the TOP half (Y > 72)                                -> TOP (scoring) cell
 * The robot must cross the half line by SWITCH_HYSTERESIS_IN before the target switches, so it does not flip-flop.
 */
public class BlueHiveGoal {

    /** Field line that splits "bottom half" from "top half" (the HIVE pivot line). */
    public static final double HALF_LINE_Y = HiveTagGeometry.PIVOT_Y_IN;
    /**
     * Aim at the CENTER of each cell: X = blue HIVE center line (84.75), Y = 72 -/+ 15.4 (56.6 bottom, 87.4 top).
     * Same Y cells as the red HIVE - the HIVEs are side by side on the pivot line.
     */
    public static final double GOAL_X = HiveTagGeometry.BLUE_HIVE_X_IN;
    public static final double CELL_OFFSET_Y = 15.4;
    public static final double GOAL_BOTTOM_Y = HALF_LINE_Y - CELL_OFFSET_Y; // 56.6
    public static final double GOAL_TOP_Y = HALF_LINE_Y + CELL_OFFSET_Y;
    public static final double SWITCH_HYSTERESIS_IN = 3.0;

    private boolean aimTop;

    public BlueHiveGoal(double startY) {
        aimTop = startY > HALF_LINE_Y;
    }

    /** Call every loop with the robot's field Y. */
    public void update(double robotY) {
        if (robotY > HALF_LINE_Y + SWITCH_HYSTERESIS_IN) aimTop = true;
        else if (robotY < HALF_LINE_Y - SWITCH_HYSTERESIS_IN) aimTop = false;
    }

    public boolean aimingTop() {
        return aimTop;
    }

    public double x() {
        return GOAL_X;
    }

    public double y() {
        return aimTop ? GOAL_TOP_Y : GOAL_BOTTOM_Y;
    }
}
