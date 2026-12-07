package org.firstinspires.ftc.teamcode.biobuzz.comp1.turret;

/**
 * What Aryan's TeleOp and the DCI2 autos need from a turret, so the same OpMode code can run either turret:
 *   AryanAxonTurret - Axon CR servo "TurretServo" + analog "TurretEncoder"
 *   MotorTurret     - motor "turretMotor" with Nandu's PIDF (TurretFixPidf), used while the servo is broken
 * Angles: degrees from FRONT, + = counter-clockwise (robot left).
 */
public interface TurretDrive {
    /** Read the encoder. Once per loop, after the bulk read. */
    void update();

    double angleDeg();

    /** Raw encoder reading for telemetry ("1.234 V" or "-56 ticks"). */
    String encoderText();

    /** Point at a field position (robot pose inches / radians). Returns the target, deg. */
    double aimAt(double x, double y, double heading, double goalX, double goalY);

    /** Like aimAt, plus offsetDeg (+ = further LEFT). */
    double aimAt(double x, double y, double heading, double goalX, double goalY, double offsetDeg);

    /** Hold a robot-relative angle. Returns the target, deg. */
    double holdDeg(double deg);

    /** stick -1..1, + = counter-clockwise. Stops still apply. */
    void manual(double stick);

    void stop();

    double power();

    double minDeg();

    double maxDeg();

    /** "The turret points at the FRONT right now." */
    void requestZero();

    /** Call every loop after update(). True while a zero is in progress: do not command the turret this loop. */
    boolean serviceZero();

    String zeroStatus();

    void updateHeading(double headingRad);

    void noteHeadingShift(double dHeadingRad);

    void resetHeadingTracking();

    double robotOmegaDeg();
}
