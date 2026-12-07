package org.firstinspires.ftc.teamcode.biobuzz.comp1.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix.TurretFixPidf;

/**
 * MOTOR turret (while the Axon servo is broken): motor "turretMotor" (TurretConstants.TURRET_MOTOR_NAME), driven by
 * NANDU'S PIDF (TurretFixPidf: KP / KI / KD / KF / KS, MAX_POWER, TOLERANCE_TICKS - tuned in "Turret Fix - PIDF
 * Tuner"). Same interface as AryanAxonTurret, so Aryan's TeleOp and the DCI2 autos run it unchanged.
 *
 * ENCODER (TurretConstants, the team's measured positions): 400 ticks = one turret turn (0.9 deg per tick),
 *   0 ticks = FRONT (reset at INIT - the turret MUST face the robot front when INIT is pressed),
 *   left / counter-clockwise stop +133.3 ticks = +120 deg, right / clockwise stop -300 ticks = -270 deg.
 * Auto aim asks for at most 5 deg inside those (-265 .. +115). Re-zero any time: face front, requestZero().
 */
public class MotorTurret implements TurretDrive {

    /** Manual (stick) power at full stick. */
    public static double MANUAL_POWER = 0.4;
    /** Near the back both ends reach about the same direction: stay on the current side unless it's this much better. */
    private static final double BACK_HYSTERESIS_DEG = 15.0;
    private static final double ZERO_MAX_SPEED_TPS = 5.0, ZERO_TIMEOUT_SEC = 2.0;

    private final DcMotorEx motor;
    private final TurretFixPidf pid = new TurretFixPidf();
    private final ElapsedTime clock = new ElapsedTime();

    /** Encoder ticks at FRONT (0 after the INIT reset; moved by a re-zero). */
    private double zeroTicks = 0;
    private double ticks, velTps, angle;
    private double lastPower = 0;

    private boolean zeroPending = false;
    private double zeroStart;
    private int zeroCount = 0;
    private String zeroStatus = "zeroed at INIT (encoder reset) - turret must have faced FRONT";

    private double prevHeading, prevHeadingTime, robotOmegaDeg = 0;
    private boolean hasPrevHeading = false;

    public MotorTurret(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, TurretConstants.TURRET_MOTOR_NAME);
        motor.setDirection(TurretConstants.TURRET_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); // 0 ticks = where it is now (FRONT)
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);    // raw power from the PIDF; encoder still read
        motor.setPower(0);
        update();
    }

    // ======================= READ =======================
    @Override
    public void update() {
        ticks = motor.getCurrentPosition() - zeroTicks;
        velTps = motor.getVelocity();
        angle = TurretConstants.ticksToDeg(ticks);
    }

    @Override
    public double angleDeg() {
        return angle;
    }

    @Override
    public String encoderText() {
        return String.format(java.util.Locale.US, "%+.0f ticks", ticks);
    }

    @Override
    public double power() {
        return lastPower;
    }

    @Override
    public double minDeg() {
        return TurretConstants.MIN_DEG;
    }

    @Override
    public double maxDeg() {
        return TurretConstants.MAX_DEG;
    }

    // ======================= MOTION =======================
    @Override
    public double aimAt(double x, double y, double heading, double goalX, double goalY) {
        return aimAt(x, y, heading, goalX, goalY, 0);
    }

    @Override
    public double aimAt(double x, double y, double heading, double goalX, double goalY, double offsetDeg) {
        double target = chooseTarget(TurretController.desiredDeg(x, y, heading, goalX, goalY) + offsetDeg);
        // Robot turning counter-clockwise -> the turret turns clockwise (relative to the robot) to stay on target
        drive(target, degToTicks(-robotOmegaDeg));
        return target;
    }

    @Override
    public double holdDeg(double deg) {
        double target = Range.clip(deg, minDeg(), maxDeg());
        drive(target, 0);
        return target;
    }

    @Override
    public void manual(double stick) {
        pid.reset();
        setPower(pid.respectBoundaries(Range.clip(stick, -1, 1) * MANUAL_POWER, ticks));
    }

    @Override
    public void stop() {
        pid.reset();
        setPower(0);
    }

    private void drive(double targetDeg, double feedRateTps) {
        setPower(pid.update(degToTicks(targetDeg), ticks, velTps, feedRateTps)); // hard stops applied inside
    }

    private void setPower(double power) {
        lastPower = power;
        motor.setPower(power);
    }

    /** Of desired + k*360, the one inside the aim range closest to where the turret is (same as AryanAxonTurret). */
    private double chooseTarget(double desired) {
        double lo = minDeg(), hi = maxDeg();
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double c = desired + 360.0 * k;
            if (c < lo || c > hi) continue;
            if (Double.isNaN(best) || Math.abs(c - angle) < Math.abs(best - angle)) best = c;
        }
        double nearEnd = Math.abs(angle - lo) < Math.abs(angle - hi) ? lo : hi;
        if (Double.isNaN(best)) return nearEnd; // in the gap behind: wait at the nearer end
        if (Math.abs(best - angle) > 180.0) {
            for (int k = -2; k <= 2; k++) {
                double c = desired + 360.0 * k;
                if (Math.abs(c - nearEnd) < BACK_HYSTERESIS_DEG && Math.abs(c - angle) < Math.abs(best - angle)) {
                    return nearEnd;
                }
            }
        }
        return best;
    }

    private static double degToTicks(double deg) {
        return deg / 360.0 * TurretConstants.TICKS_PER_TURRET_REV;
    }

    // ======================= ZERO =======================
    @Override
    public void requestZero() {
        zeroPending = true;
        zeroStart = clock.seconds();
        zeroStatus = "stopping first...";
    }

    @Override
    public boolean serviceZero() {
        if (!zeroPending) return false;
        stop();
        double waited = clock.seconds() - zeroStart;
        if (waited > 0.15 && Math.abs(velTps) <= ZERO_MAX_SPEED_TPS) {
            zeroTicks += ticks; // here = 0
            ticks = 0;
            angle = 0;
            zeroPending = false;
            zeroCount++;
            zeroStatus = String.format(java.util.Locale.US, "re-zeroed %d time(s)", zeroCount);
        } else if (waited > ZERO_TIMEOUT_SEC) {
            zeroPending = false;
            zeroStatus = "NOT zeroed - the turret was still moving, try again";
        }
        return true;
    }

    @Override
    public String zeroStatus() {
        return zeroStatus;
    }

    // ======================= ROBOT TURN RATE (feedforward) =======================
    @Override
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

    @Override
    public void noteHeadingShift(double dHeadingRad) {
        prevHeading += dHeadingRad;
    }

    @Override
    public void resetHeadingTracking() {
        hasPrevHeading = false;
        robotOmegaDeg = 0;
    }

    @Override
    public double robotOmegaDeg() {
        return robotOmegaDeg;
    }
}
