package org.firstinspires.ftc.teamcode.biobuzz.comp1.turret;

/**
 * Shared turret numbers used by TurretEncoderTest and TurretAimTag.
 *
 * TURRET ANGLE CONVENTION (same as Pedro heading)
 *   - 0 deg   = turret pointing out the FRONT of the robot (where it must be when you press INIT)
 *   - +deg    = counter-clockwise when looking DOWN on the robot from above (toward robot left)
 *   - wrapped display range is -180 .. +180
 *   - limits below are CONTINUOUS degrees from zero (not wrapped), so a turret that can do 270 deg total
 *     can have e.g. MIN = -135, MAX = +135, and a turret that can do more than a full turn can go past 180.
 */
public final class TurretConstants {

    private TurretConstants() {}

    public static final String TURRET_MOTOR_NAME = "turretMotor";

    /**
     * Flip this until turning the turret COUNTER-CLOCKWISE (seen from above) makes the angle go UP in
     * TurretEncoderTest.
     */
    public static final boolean TURRET_REVERSED = false;

    /**
     * Encoder ticks for ONE full turret revolution = motor encoder ticks per motor rev * gear ratio.
     * e.g. goBILDA 5203 312 rpm = 537.7 ticks/rev, with a 100:20 turret ring -> 537.7 * 5 = 2688.5.
     * To measure: in TurretEncoderTest zero it facing front, rotate exactly 180 deg, then ticks * 2.
     */
    public static final double TICKS_PER_TURRET_REV = 400.0; // measured: +200 ticks for 180 deg to the left

    /** Soft limits in continuous degrees (fill these in from TurretEncoderTest; keep a few degrees of margin). */
    /**
     * Turret limits the team measured as RAW TICKS in "Turret Fix - Manual + Limits" (0 = turret pointing out the
     * robot FRONT at INIT; + = counter-clockwise / robot LEFT, - = clockwise / robot RIGHT):
     *   left (counter-clockwise) stop  +133.3 ticks = +120 deg
     *   right (clockwise) stop         -300 ticks   = -270 deg
     * (angle = ticks / 400 * 360). Was -150 / +250 ticks before.
     */
    public static final double PHYSICAL_MIN_TICKS = -300.0;      // right / clockwise stop
    public static final double PHYSICAL_MAX_TICKS = 400.0 / 3.0; // left / counter-clockwise stop: 133.3 ticks
    public static final double PHYSICAL_MIN_DEG = PHYSICAL_MIN_TICKS / TICKS_PER_TURRET_REV * 360.0; // -270
    public static final double PHYSICAL_MAX_DEG = PHYSICAL_MAX_TICKS / TICKS_PER_TURRET_REV * 360.0; // +120
    /** Extra margin kept inside those limits (0 = use them exactly). Raise this if it ever touches a stop. */
    public static final double STOP_MARGIN_DEG = 0.0;
    /**
     * Code HARD limits: power is cut here and scaled down within LIMIT_SLOWDOWN_DEG before them, so it can't coast
     * into the stops.  With no margin: -270 deg = -300 ticks, +120 deg = +133.3 ticks.
     */
    public static final double HARD_MIN_DEG = PHYSICAL_MIN_DEG + STOP_MARGIN_DEG; // -270 (-300 ticks)
    public static final double HARD_MAX_DEG = PHYSICAL_MAX_DEG - STOP_MARGIN_DEG; // +120 (+133.3 ticks)
    /** Furthest the auto aim will ASK for (5 deg inside the code hard limits): -265 .. +115. */
    public static final double MIN_DEG = HARD_MIN_DEG + 5.0;
    public static final double MAX_DEG = HARD_MAX_DEG - 5.0;
    /** Within this many degrees of a hard limit, power toward that limit is scaled down to 0 at the limit. */
    public static final double LIMIT_SLOWDOWN_DEG = 30.0;

    /** Turret rotation center relative to robot center, inches (forward = robot front, left = robot left). */
    public static final double TURRET_FORWARD_IN = -16.5 / 4.0; // middle of the back half (robot length 16.5). MEASURE.
    public static final double TURRET_LEFT_IN = 0.0;

    public static double ticksToDeg(double ticks) {
        return ticks / TICKS_PER_TURRET_REV * 360.0;
    }

    /** Wraps to -180 .. +180. */
    public static double wrap180(double deg) {
        deg %= 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg <= -180.0) deg += 360.0;
        return deg;
    }

    /** Wraps to 0 .. 360. */
    public static double wrap360(double deg) {
        deg %= 360.0;
        if (deg < 0) deg += 360.0;
        return deg;
    }
}
