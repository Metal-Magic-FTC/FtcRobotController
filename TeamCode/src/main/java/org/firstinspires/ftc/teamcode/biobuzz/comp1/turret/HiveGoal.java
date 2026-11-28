package org.firstinspires.ftc.teamcode.biobuzz.comp1.turret;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry;

/**
 * Which cell of an alliance's HIVE the turret aims at. RedHiveGoal and BlueHiveGoal only set the X line and the
 * cell centers; the choice is the same on both sides because the field is mirrored left-right (X), not in Y:
 *   robot in the BOTTOM half of the field (Y < 72, audience side) -> BOTTOM (audience) cell
 *   robot in the TOP half (Y > 72)                                -> TOP (scoring) cell
 * The robot must cross the half line by SWITCH_HYSTERESIS_IN before the target switches, so it does not flip-flop.
 */
public class HiveGoal {

    /** Field line that splits "bottom half" from "top half" (the HIVE pivot line). */
    public static final double HALF_LINE_Y = HiveTagGeometry.PIVOT_Y_IN;
    public static final double SWITCH_HYSTERESIS_IN = 3.0;

    private final String name;
    private final double goalX, bottomY, topY;
    private boolean aimTop;

    protected HiveGoal(String name, double goalX, double bottomY, double topY, double startY) {
        this.name = name;
        this.goalX = goalX;
        this.bottomY = bottomY;
        this.topY = topY;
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
        return goalX;
    }

    public double y() {
        return aimTop ? topY : bottomY;
    }

    /** "RED" or "BLUE", for telemetry. */
    public String name() {
        return name;
    }
}
