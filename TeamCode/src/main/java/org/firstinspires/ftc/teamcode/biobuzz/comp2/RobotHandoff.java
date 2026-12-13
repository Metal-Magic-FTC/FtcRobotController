package org.firstinspires.ftc.teamcode.biobuzz.comp2;

import com.pedropathing.math.Pose;

/**
 * AUTO -> TELEOP: the auto saves where the robot is every loop, and the TeleOp starts from there instead of searching
 * for AprilTags. Static fields survive from one OpMode to the next (not an app restart or a power cycle).
 *
 * Only used if it is fresh and from the same alliance. If the robot was carried somewhere else in between, the pose is
 * wrong: the TeleOp's camera check re-localizes it, or press gamepad2 B.
 */
public final class RobotHandoff {

    private RobotHandoff() {}

    /** Older than this = not the same match any more. The real gap between auto and TeleOp is about 8 s. */
    private static final double MAX_AGE_SEC = 60.0;

    private static Pose pose;
    private static boolean blue;
    private static long savedNanos;

    /** Auto: every loop, with the live pose. */
    public static void save(Pose robotPose, boolean blueAlliance) {
        double sum = robotPose.x() + robotPose.y() + robotPose.heading();
        if (Double.isNaN(sum) || Double.isInfinite(sum)) return;
        pose = robotPose;
        blue = blueAlliance;
        savedNanos = System.nanoTime();
    }

    /** The auto's last pose, or null if there is none, it is too old, or it was the other alliance. */
    public static Pose load(boolean blueAlliance) {
        if (pose == null || blue != blueAlliance || ageSec() > MAX_AGE_SEC) return null;
        return pose;
    }

    public static double ageSec() {
        return (System.nanoTime() - savedNanos) / 1e9;
    }

    /** Auto INIT and TeleOp START: from here on the saved pose is not where the robot is. */
    public static void clear() {
        pose = null;
    }
}
