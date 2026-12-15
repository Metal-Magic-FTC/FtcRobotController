package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.handoff;

import com.pedropathing.math.Pose;

/**
 * AUTO -> TELEOP handoff for comp1. The auto saves, every loop:
 *   - where the robot is (Pedro pose)
 *   - the turret's "front" encoder voltage (so the TeleOp reads the real turret angle without re-zeroing)
 *   - the turret angle (for telemetry)
 * Static fields survive from one OpMode to the next, NOT an app restart or a power cycle. Only used if fresh.
 * If the robot is moved between auto and TeleOp the pose is wrong: use the TeleOp's gamepad1 CIRCLE reset.
 */
public final class AutoHandoff {

    private AutoHandoff() {}

    /** Older than this = not the same match. The real auto -> TeleOp gap is ~8 s; this leaves room for a slow ref. */
    public static final double MAX_AGE_SEC = 120.0;

    private static Pose pose;
    private static double turretFrontVolts = Double.NaN, turretDeg = Double.NaN;
    private static long savedNanos;

    /** Auto: every loop. */
    public static void save(Pose robotPose, double frontVolts, double turretAngleDeg) {
        if (robotPose == null) return;
        double sum = robotPose.x() + robotPose.y() + robotPose.heading();
        if (Double.isNaN(sum) || Double.isInfinite(sum)) return;
        pose = robotPose;
        turretFrontVolts = frontVolts;
        turretDeg = turretAngleDeg;
        savedNanos = System.nanoTime();
    }

    public static boolean fresh() {
        return pose != null && ageSec() <= MAX_AGE_SEC;
    }

    /** Last auto pose, or null if none / too old. */
    public static Pose pose() {
        return fresh() ? pose : null;
    }

    /** Turret "front" voltage from the auto, or NaN if none / too old / the auto's turret never zeroed. */
    public static double turretFrontVolts() {
        return fresh() ? turretFrontVolts : Double.NaN;
    }

    public static double turretDeg() {
        return fresh() ? turretDeg : Double.NaN;
    }

    public static double ageSec() {
        return (System.nanoTime() - savedNanos) / 1e9;
    }

    /** After the TeleOp has used it: from here on it is not where the robot is. */
    public static void clear() {
        pose = null;
        turretFrontVolts = turretDeg = Double.NaN;
    }
}
