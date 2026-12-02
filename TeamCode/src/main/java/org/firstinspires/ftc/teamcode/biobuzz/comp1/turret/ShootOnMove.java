package org.firstinspires.ftc.teamcode.biobuzz.comp1.turret;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

/**
 * SHOOT ON THE MOVE. A ball leaving a moving robot keeps the robot's velocity, so while the ball flies (time of flight
 * t) it drifts by (turret velocity) * t. To cancel that, aim at a "virtual goal" moved the OTHER way:
 *
 *   virtual goal = goal - (turret velocity) * t
 *
 * Driving toward the goal -> the virtual goal is closer (shoot softer); away -> further (harder); sideways -> the
 * turret leads the other way (over/undershoots the angle). The turret aims at the virtual goal AND the launcher speed
 * comes from the distance to it. t depends on that distance, so it is solved a few times (it settles quickly).
 *
 * Turret velocity = robot velocity + the robot's spin swinging the turret (it sits behind the robot center).
 *
 * Time of flight (no drag) from the launcher geometry: ball leaves at LAUNCH_ANGLE_DEG and must come down through the
 * cell RISE_IN above the launch point, d inches away:   t = sqrt(2 * (d * tan(angle) - rise) / g)   (~0.75 s at 55 in)
 * plus LAUNCH_DELAY_SEC from the transfer pushing the ball to it leaving the wheel.
 *
 * TUNE: drive past the goal sideways at a steady speed and shoot. Ball lands BEHIND the robot's motion (didn't lead
 * enough) -> raise LEAD_SCALE; lands AHEAD -> lower it. Standing still nothing changes.
 */
public final class ShootOnMove {

    private ShootOnMove() {}

    /** Launch angle above horizontal (the hood), degrees. */
    public static double LAUNCH_ANGLE_DEG = 70.0;
    /** Height of the cell opening above the ball's launch point, inches. */
    public static double RISE_IN = 42.0;
    /** Transfer push -> ball leaving the wheel, seconds. */
    public static double LAUNCH_DELAY_SEC = 0.10;
    /** Multiplies the whole correction: 0 = off, 1 = physics, >1 lead more. TUNE with real moving shots. */
    public static double LEAD_SCALE = 1.0;
    /** Robot speeds below this (in/s) are treated as standing still (odometry noise). */
    public static double MIN_SPEED_IN_S = 2.0;
    /** Smoothing of the velocity (0..1, lower = smoother, more lag). */
    public static double VELOCITY_SMOOTHING = 0.35;

    private static final double G_IN_S2 = 386.09;

    /** Seconds the ball is in the air to a cell d inches away (horizontal), plus the launch delay. */
    public static double timeOfFlight(double distanceIn) {
        double h = distanceIn * Math.tan(Math.toRadians(LAUNCH_ANGLE_DEG)) - RISE_IN;
        return Math.sqrt(2.0 * Math.max(h, 1.0) / G_IN_S2) + LAUNCH_DELAY_SEC;
    }

    // ---- filtered turret velocity (field frame, in/s) ----
    private double vx = 0, vy = 0;
    // ---- last result ----
    private double aimX, aimY, distanceIn, flightSec, leadIn;

    /** Per-OpMode instance (keeps the velocity smoothing). */
    public static ShootOnMove create() {
        return new ShootOnMove();
    }

    /**
     * Run once per loop.
     * @param pose  robot pose (field, inches / radians)
     * @param vel   follower.velocity(): robot velocity in FIELD coordinates (in/s) and spin (rad/s)
     * @param goalX the real target
     * @param on    false = aim straight at the goal (no lead)
     */
    public void update(Pose pose, Velocity vel, double goalX, double goalY, boolean on) {
        double h = pose.heading(), c = Math.cos(h), s = Math.sin(h);
        // Turret pivot on the field
        double ox = TurretConstants.TURRET_FORWARD_IN * c - TurretConstants.TURRET_LEFT_IN * s;
        double oy = TurretConstants.TURRET_FORWARD_IN * s + TurretConstants.TURRET_LEFT_IN * c;
        double tx = pose.x() + ox, ty = pose.y() + oy;

        // Turret pivot velocity = robot velocity + spin x offset
        double rawVx = 0, rawVy = 0;
        if (vel != null && !Double.isNaN(vel.vx) && !Double.isNaN(vel.vy)) {
            double w = Double.isNaN(vel.omega) ? 0 : vel.omega;
            rawVx = vel.vx - w * oy;
            rawVy = vel.vy + w * ox;
        }
        vx += VELOCITY_SMOOTHING * (rawVx - vx);
        vy += VELOCITY_SMOOTHING * (rawVy - vy);
        boolean moving = on && Math.hypot(vx, vy) >= MIN_SPEED_IN_S && LEAD_SCALE > 0;

        aimX = goalX;
        aimY = goalY;
        distanceIn = Math.hypot(goalX - tx, goalY - ty);
        flightSec = timeOfFlight(distanceIn);
        if (moving) {
            for (int i = 0; i < 4; i++) { // t depends on the distance to the virtual goal: settle it
                double lead = LEAD_SCALE * flightSec;
                aimX = goalX - vx * lead;
                aimY = goalY - vy * lead;
                distanceIn = Math.hypot(aimX - tx, aimY - ty);
                flightSec = timeOfFlight(distanceIn);
            }
        }
        leadIn = Math.hypot(aimX - goalX, aimY - goalY);
    }

    /** Where to aim the turret (field inches). */
    public double aimX() {
        return aimX;
    }

    public double aimY() {
        return aimY;
    }

    /** Turret-to-virtual-goal distance: use it for the launcher speed. */
    public double distanceIn() {
        return distanceIn;
    }

    public double flightSec() {
        return flightSec;
    }

    /** How far the aim point is moved from the real goal, inches (0 standing still). */
    public double leadIn() {
        return leadIn;
    }

    /** Filtered turret speed, in/s. */
    public double speedInS() {
        return Math.hypot(vx, vy);
    }
}
