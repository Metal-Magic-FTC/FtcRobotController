package org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretConstants;

/**
 * Odometry turret aim for the turretFix OpModes (no TurretController). Each loop, from the robot pose:
 *   1. pick the red HIVE cell for the robot's half of the field (with hysteresis on the Y = 72 line)
 *   2. the robot-relative turret angle that points at it
 *   3. the "wrapping": of that angle +/- 360, the one inside the aim limits closest to the previous target
 *   4. the target in encoder ticks (NOT rounded) and how fast it is moving (feedforward), from the robot's motion
 * Positive = counter-clockwise (left), same as the encoder.
 */
public class TurretFixAim {

    // ======================= HIVE TARGETS (estimated from the competition manual) =======================
    // Red HIVE line X = 72 - 25.5/2 = 59.25 (Fig 9-10). Cell centers along the HIVE = pivot line Y 72 +/- (42.91 - 12.04)/2
    // = +/-15.44 (Fig 9-9). Nudge these if shots land consistently to one side.
    /** Robot on the far / red wall half (Y > 72): RED WALL cell, tags 30-33. */
    public static final double RED_WALL_TARGET_X = 59.25, RED_WALL_TARGET_Y = 87.44;
    /** Robot on the audience half (Y < 72): AUDIENCE cell, tags 34-37. */
    public static final double AUDIENCE_TARGET_X = 59.25, AUDIENCE_TARGET_Y = 56.56;
    /** Field half line that decides the side (the field is 144 in deep). */
    public static final double HALF_LINE_Y = 72.0;
    /** Robot must be this far past the half line before the target switches sides. */
    public static final double SIDE_HYSTERESIS_IN = 3.0;

    /** true = aiming at the RED WALL cell, false = the AUDIENCE cell. */
    private boolean redWallSide;
    private double targetX, targetY;
    /** Last chosen turret angle (continuous degrees, inside the limits). */
    private double targetDeg = 0;
    private double desiredDeg = 0, targetTicks = 0, rateTps = 0;

    public TurretFixAim(double startY) {
        redWallSide = startY > HALF_LINE_Y;
        updateSide(startY);
    }

    /**
     * Run the aim for this loop. Afterwards read targetTicks() (exact, inside the aim limits) and rateTps().
     */
    public void update(Pose pose, Velocity vel) {
        updateSide(pose.y());
        desiredDeg = desiredDeg(pose.x(), pose.y(), pose.heading());
        targetDeg = chooseWrapped(desiredDeg, targetDeg);
        double raw = targetDeg / 360.0 * TurretConstants.TICKS_PER_TURRET_REV;
        targetTicks = TurretFixPidf.clipTarget(raw);
        // Feedforward only while the target is really inside the limits (clipped = parked at a limit, not moving)
        rateTps = targetTicks == raw ? aimRateDps(pose, vel) / 360.0 * TurretConstants.TICKS_PER_TURRET_REV : 0;
    }

    /** After the turret was moved by hand or re-zeroed: continue wrapping from where it actually is. */
    public void syncTo(double turretDeg) {
        targetDeg = turretDeg;
    }

    public double targetTicks() {
        return targetTicks;
    }

    public double rateTps() {
        return rateTps;
    }

    public double targetDeg() {
        return targetDeg;
    }

    /** Robot-relative angle to the cell (-180..180) before wrapping. */
    public double desiredDegRaw() {
        return desiredDeg;
    }

    public boolean redWallSide() {
        return redWallSide;
    }

    public double targetX() {
        return targetX;
    }

    public double targetY() {
        return targetY;
    }

    /** Distance from the turret pivot to the chosen cell, inches (for the launcher speed). */
    public double distanceIn(Pose p) {
        double[] t = turretXY(p);
        return Math.hypot(targetX - t[0], targetY - t[1]);
    }

    // ======================= MATH =======================
    private void updateSide(double robotY) {
        if (robotY > HALF_LINE_Y + SIDE_HYSTERESIS_IN) redWallSide = true;
        else if (robotY < HALF_LINE_Y - SIDE_HYSTERESIS_IN) redWallSide = false;
        targetX = redWallSide ? RED_WALL_TARGET_X : AUDIENCE_TARGET_X;
        targetY = redWallSide ? RED_WALL_TARGET_Y : AUDIENCE_TARGET_Y;
    }

    private static double[] turretXY(Pose p) {
        double h = p.heading();
        return new double[]{
                p.x() + TurretConstants.TURRET_FORWARD_IN * Math.cos(h) - TurretConstants.TURRET_LEFT_IN * Math.sin(h),
                p.y() + TurretConstants.TURRET_FORWARD_IN * Math.sin(h) + TurretConstants.TURRET_LEFT_IN * Math.cos(h)};
    }

    /** Robot-relative turret angle (-180..180, + = counter-clockwise) from the turret's spot to the chosen cell. */
    private double desiredDeg(double x, double y, double h) {
        double[] t = turretXY(new Pose(x, y, h));
        double fieldDeg = Math.toDegrees(Math.atan2(targetY - t[1], targetX - t[0]));
        return TurretConstants.wrap180(fieldDeg - Math.toDegrees(h));
    }

    /**
     * How fast the turret angle that points at the HIVE is changing, deg/s (robot-relative, + = counter-clockwise):
     * the direction from the turret to the target turns as the turret moves, minus the robot's own turning.
     */
    private double aimRateDps(Pose p, Velocity v) {
        double h = p.heading(), c = Math.cos(h), s = Math.sin(h);
        double ox = TurretConstants.TURRET_FORWARD_IN * c - TurretConstants.TURRET_LEFT_IN * s;
        double oy = TurretConstants.TURRET_FORWARD_IN * s + TurretConstants.TURRET_LEFT_IN * c;
        double pvx = v.vx - v.omega * oy, pvy = v.vy + v.omega * ox; // turret pivot velocity, field frame
        double dx = targetX - (p.x() + ox), dy = targetY - (p.y() + oy);
        double r2 = dx * dx + dy * dy;
        if (r2 < 1) return 0;
        return Math.toDegrees((dy * pvx - dx * pvy) / r2 - v.omega);
    }

    /**
     * Of desired + k*360, the one inside MIN_DEG..MAX_DEG closest to the previous target (so it never spins the long
     * way round, and never flips between two equal choices). If none fits, the nearer limit.
     */
    public static double chooseWrapped(double desired, double previous) {
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double c = desired + 360.0 * k;
            if (c < TurretConstants.MIN_DEG || c > TurretConstants.MAX_DEG) continue;
            if (Double.isNaN(best) || Math.abs(c - previous) < Math.abs(best - previous)) best = c;
        }
        if (!Double.isNaN(best)) return best;
        return Math.abs(previous - TurretConstants.MIN_DEG) < Math.abs(previous - TurretConstants.MAX_DEG)
                ? TurretConstants.MIN_DEG : TurretConstants.MAX_DEG;
    }
}
