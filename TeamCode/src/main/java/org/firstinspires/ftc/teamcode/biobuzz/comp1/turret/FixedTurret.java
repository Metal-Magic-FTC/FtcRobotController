package org.firstinspires.ftc.teamcode.biobuzz.comp1.turret;

/**
 * NO TURRET: the launcher is fixed (pointing out the robot FRONT, where the turret's 0 was), so the ROBOT turns to aim.
 * No hardware is touched. aimAt() just works out how far the ROBOT has to turn (deg, + = left / counter-clockwise) and
 * returns it; angleDeg() is always 0. So "turret target - turret angle" = how far the robot still has to turn, and the
 * OpModes that use this (the NO TURRET autos / TeleOps) turn the robot by that much before shooting.
 */
public class FixedTurret implements TurretDrive {

    private double aimDeg = Double.NaN;
    private double prevHeading, prevHeadingTime, robotOmegaDeg = 0;
    private boolean hasPrevHeading = false;
    private final com.qualcomm.robotcore.util.ElapsedTime clock = new com.qualcomm.robotcore.util.ElapsedTime();

    @Override public void update() {}

    @Override public double angleDeg() {
        return 0;
    }

    @Override public String encoderText() {
        return "no turret (robot aims)";
    }

    @Override public double aimAt(double x, double y, double heading, double goalX, double goalY) {
        return aimAt(x, y, heading, goalX, goalY, 0);
    }

    /** How far the ROBOT must turn to point the launcher at the goal (+ = left), deg, -180..180. */
    @Override public double aimAt(double x, double y, double heading, double goalX, double goalY, double offsetDeg) {
        aimDeg = TurretConstants.wrap180(TurretController.desiredDeg(x, y, heading, goalX, goalY) + offsetDeg);
        return aimDeg;
    }

    /** The launcher can only point at 0 (front). */
    @Override public double holdDeg(double deg) {
        aimDeg = Double.NaN;
        return 0;
    }

    @Override public void manual(double stick) {}

    @Override public void stop() {}

    @Override public double power() {
        return 0;
    }

    @Override public double minDeg() {
        return 0;
    }

    @Override public double maxDeg() {
        return 0;
    }

    @Override public void requestZero() {}

    @Override public boolean serviceZero() {
        return false;
    }

    @Override public String zeroStatus() {
        return "no turret";
    }

    @Override public void updateHeading(double headingRad) {
        double now = clock.seconds();
        double dt = now - prevHeadingTime;
        if (hasPrevHeading && dt > 1e-4) {
            double omega = TurretConstants.wrap180(Math.toDegrees(headingRad - prevHeading)) / dt;
            robotOmegaDeg += 0.5 * (omega - robotOmegaDeg);
        }
        prevHeading = headingRad;
        prevHeadingTime = now;
        hasPrevHeading = true;
    }

    @Override public void noteHeadingShift(double dHeadingRad) {
        prevHeading += dHeadingRad;
    }

    @Override public void resetHeadingTracking() {
        hasPrevHeading = false;
        robotOmegaDeg = 0;
    }

    @Override public double robotOmegaDeg() {
        return robotOmegaDeg;
    }
}
