package org.firstinspires.ftc.teamcode.biobuzz.comp1.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix.TurretFixPidf;

/**
 * Turret for "Aryan's TeleOp Red": Nandu's PIDF, wrapping and boundaries (TurretFixOdoAim / TurretFixPidf).
 *
 * THE ENCODER IS NEVER RESET except by requestReset(). The constructor does NOT reset it: the count carries on from
 * whatever ran before (an Auto or another TeleOp that zeroed it), or is 0 wherever the turret was at power-on.
 */
public class AryanTurret {

    private static final double MANUAL_POWER = 0.3;
    /** A reset only happens once the turret is slower than this (ticks/s), so the zero is not taken while moving. */
    private static final double RESET_MAX_SPEED = 5;
    private static final double RESET_TIMEOUT_SEC = 1.0;
    /** More ticks than this per second is impossible for this turret: a bad encoder read / noise. */
    private static final double IMPOSSIBLE_TPS = 3500;

    private final DcMotorEx motor;
    private final TurretFixPidf pid = new TurretFixPidf();
    private final ElapsedTime clock = new ElapsedTime();

    private double targetDeg;
    private double power = 0;
    private double prevHeading, prevHeadingTime, robotOmegaDeg = 0;
    private boolean hasPrevHeading = false;

    private boolean resetPending = false;
    private double resetStart;
    private int resetCount = 0;
    private String resetStatus = "never this run";

    // diagnostics
    private int prevTicks;
    private double prevTicksTime = Double.NaN;
    private int jumpCount = 0, biggestJump = 0;

    public AryanTurret(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, TurretConstants.TURRET_MOTOR_NAME);
        motor.setDirection(TurretConstants.TURRET_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // raw power; does NOT touch the count
        motor.setPower(0);
        targetDeg = angleDeg();
    }

    // ======================= STATE =======================
    public int ticks() {
        return motor.getCurrentPosition();
    }

    public double angleDeg() {
        return TurretConstants.ticksToDeg(ticks());
    }

    public double power() {
        return power;
    }

    public String pidTerms() {
        return pid.terms();
    }

    /** Call once per loop after the bulk read: counts encoder jumps too big to be real motion. */
    public void checkEncoder() {
        double now = clock.seconds();
        int t = ticks();
        if (!Double.isNaN(prevTicksTime)) {
            int jump = Math.abs(t - prevTicks);
            if (jump > 5 + IMPOSSIBLE_TPS * (now - prevTicksTime)) {
                jumpCount++;
                biggestJump = Math.max(biggestJump, jump);
            }
        }
        prevTicks = t;
        prevTicksTime = now;
    }

    public String encoderHealth() {
        return String.format("%d impossible jumps (biggest %d)", jumpCount, biggestJump);
    }

    /** Which hub and port the turret motor / encoder is on. */
    public String connection() {
        return motor.getConnectionInfo() + "  (port " + motor.getPortNumber() + ")";
    }

    // ======================= MOTION =======================
    /** Point at a field position. Same math, wrapping and tick rounding as TurretFixOdoAim. Returns the target, deg. */
    public double aimAt(double x, double y, double heading, double goalX, double goalY) {
        targetDeg = chooseWrapped(TurretController.desiredDeg(x, y, heading, goalX, goalY), targetDeg);
        return drive();
    }

    /** Hold an encoder position (ticks), kept inside the aim limits. Returns the target, deg. */
    public double holdTicks(double ticks) {
        targetDeg = TurretConstants.ticksToDeg(TurretFixPidf.clipTarget(ticks));
        return drive();
    }

    private double drive() {
        double targetTicks = TurretFixPidf.clipTarget(Math.round(targetDeg / 360.0 * TurretConstants.TICKS_PER_TURRET_REV));
        setPower(pid.update(targetTicks, ticks(), motor.getVelocity())); // boundaries applied inside
        return targetDeg;
    }

    /** stick -1..1, + = counter-clockwise. Boundaries still apply. */
    public void manual(double stick) {
        pid.reset();
        setPower(pid.respectBoundaries(stick * MANUAL_POWER, ticks()));
        targetDeg = angleDeg();
    }

    public void stop() {
        pid.reset();
        setPower(0);
        targetDeg = angleDeg();
    }

    private void setPower(double p) {
        power = p;
        motor.setPower(p);
    }

    /** Of desired + k*360, the one inside the limits closest to the previous target; else the nearer limit. */
    private static double chooseWrapped(double desired, double previous) {
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double c = desired + 360.0 * k;
            if (c < TurretConstants.MIN_DEG || c > TurretConstants.MAX_DEG) continue;
            if (Double.isNaN(best) || Math.abs(c - previous) < Math.abs(best - previous)) best = c;
        }
        if (!Double.isNaN(best)) return best;
        return Range.clip(previous, TurretConstants.MIN_DEG, TurretConstants.MAX_DEG) - TurretConstants.MIN_DEG
                < TurretConstants.MAX_DEG - Range.clip(previous, TurretConstants.MIN_DEG, TurretConstants.MAX_DEG)
                ? TurretConstants.MIN_DEG : TurretConstants.MAX_DEG;
    }

    // ======================= ENCODER RESET (button only) =======================
    /** "The turret points at the FRONT right now." It is zeroed as soon as it has stopped moving. */
    public void requestReset() {
        resetPending = true;
        resetStart = clock.seconds();
        resetStatus = "stopping first...";
    }

    /** Call every loop. True while a reset is in progress: do not command the turret this loop. */
    public boolean serviceReset() {
        if (!resetPending) return false;
        stop();
        double waited = clock.seconds() - resetStart;
        if (waited > 0.15 && Math.abs(motor.getVelocity()) <= RESET_MAX_SPEED) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            targetDeg = 0;
            prevTicksTime = Double.NaN; // the reset is not a jump
            resetPending = false;
            resetCount++;
            resetStatus = "reset " + resetCount + " time(s) this run";
        } else if (waited > RESET_TIMEOUT_SEC) {
            resetPending = false;
            resetStatus = "NOT reset - the turret was still moving, try again";
        }
        return true; // this loop's bulk-read position is from before the reset
    }

    public String resetStatus() {
        return resetStatus;
    }

    // ======================= ROBOT TURN RATE (only to skip blurry Limelight frames) =======================
    public void updateHeading(double headingRad) {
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

    /** The heading was corrected, not driven: don't read it as the robot turning. */
    public void noteHeadingShift(double dHeadingRad) {
        prevHeading += dHeadingRad;
    }

    public void resetHeadingTracking() {
        hasPrevHeading = false;
        robotOmegaDeg = 0;
    }

    public double robotOmegaDeg() {
        return robotOmegaDeg;
    }
}
