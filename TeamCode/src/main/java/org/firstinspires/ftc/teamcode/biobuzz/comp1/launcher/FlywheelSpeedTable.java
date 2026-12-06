package org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher;

/**
 * Launcher wheel (72 mm traction) speed vs. horizontal distance from the TURRET to the target cell.
 *
 * Speeds are hub velocity units (encoder ticks per second, what DcMotorEx.setVelocity uses), the same units as the
 * FullLaunch test. These are the REAL speeds the wheel should run (no hidden scaling): 33 - 60.3 in MEASURED 12/4 in
 * "Launch PIDF + Distance Tuner" (KP 0.0030; log: turretFix/launch_data_points.csv). Best straight line through them:
 * tps ~ 1052 + 6.88 * distance. Rows past 60.3 in are NOT measured yet - TUNE them with real shots.
 */
public final class FlywheelSpeedTable {

    private FlywheelSpeedTable() {}

    /** Horizontal turret-to-cell distance, inches (must be increasing). */
    public static final double[] DISTANCE_IN = {33, 37, 38, 41.7, 45.2, 48, 51, 54, 57.1, 60.3, 70, 85, 100, 120};
    /**
     * Launcher velocity at each distance, ticks/s. Up to 60.3 in: measured (12/4). 70 - 120 in: ESTIMATES - the old
     * physics curve (70 deg launch, ~42 in rise, no drag) re-anchored on the fit at 55 in (1430). Replace them with real
     * data points as they come in. Measured: long-range bursts dip to ~92% of target (some balls fall short there).
     */
    public static final double[] VELOCITY_TPS =
            {1285, 1290, 1310, 1340, 1370, 1390, 1410, 1420, 1450, 1455, 1551, 1668, 1781, 1921};

    /** Used before the robot knows where it is (not localized yet): the wall shot, ~55 in (fit of the 12/4 data). */
    public static final double DEFAULT_TPS = 1430;

    /** Overall trim on every speed above. 1.0 = table as written (measured speeds); 0.95 = 5% slower. */
    public static final double SPEED_SCALE = 1.025; // +2.5% on every speed, all OpModes (was 1.0)

    /** Speed for this distance, with SPEED_SCALE applied. */
    public static double velocityFor(double distanceIn) {
        return SPEED_SCALE * tableVelocity(distanceIn);
    }

    /** Straight-line interpolation between rows; flat beyond the ends. */
    private static double tableVelocity(double distanceIn) {
        if (Double.isNaN(distanceIn)) return DEFAULT_TPS;
        if (distanceIn <= DISTANCE_IN[0]) return VELOCITY_TPS[0];
        int last = DISTANCE_IN.length - 1;
        if (distanceIn >= DISTANCE_IN[last]) return VELOCITY_TPS[last];
        for (int i = 0; i < last; i++) {
            if (distanceIn <= DISTANCE_IN[i + 1]) {
                double t = (distanceIn - DISTANCE_IN[i]) / (DISTANCE_IN[i + 1] - DISTANCE_IN[i]);
                return VELOCITY_TPS[i] + t * (VELOCITY_TPS[i + 1] - VELOCITY_TPS[i]);
            }
        }
        return VELOCITY_TPS[last];
    }
}
