package org.firstinspires.ftc.teamcode.biobuzz.comp1.turret;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Axon MAX turret for "Aryan's TeleOp Red": CR servo "TurretServo" + its analog encoder wire "TurretEncoder".
 *
 * TRAVEL (360 deg total): LEFT (counter-clockwise) stop at +MAX_DEG = +90, RIGHT (clockwise) stop at MIN_DEG = -270.
 * Both stops point the same way (90 deg to the robot's left); the turret can never pass through there.
 *
 * FRONT (0 deg) = where the turret is when it is zeroed: at INIT (once the Axon is awake) and on gamepad2 right stick
 * click. The angle is measured from the voltage at front: turning LEFT makes the voltage go DOWN (it wraps 0 <-> 3.3 V
 * somewhere in the travel; handled here). The wrap is cut in the middle of the small unused gap between the stops, so
 * the angle never jumps anywhere inside the travel. The stops are relative to front, so ZERO WITH THE TURRET FACING FRONT.
 *
 * Angles: 0 = front, + = counter-clockwise from above (robot left), degrees. Gains: AxonTurretController (KP, KD, KV,
 * KS_LEFT / KS_RIGHT, TOLERANCE_DEG, MAX_POWER, SLEW_PER_SEC) - tune them with "Aryan Axon Turret Tuner".
 */
public class AryanAxonTurret implements TurretDrive {

    // ======================= TRAVEL (degrees from FRONT, + = left / counter-clockwise) =======================
    /** LEFT (counter-clockwise) stop. */
    public static final double MAX_DEG = 90.0;
    /** RIGHT (clockwise) stop. */
    public static final double MIN_DEG = -270.0;
    /**
     * DIRECTION CHECK (Aryan's TeleOp, auto aim off): gamepad2 RB must turn the turret to the robot's LEFT (90 deg) and
     * the angle must read +90. If RB turns it to the RIGHT instead (everything mirrored), set MIRRORED = true: it
     * flips the encoder direction AND the servo direction together.
     */
    public static final boolean MIRRORED = false;
    /**
     * Only if the turret RUNS AWAY into a stop instead of holding (servo and encoder disagree): flip this. The tuner's
     * START test says "SERVO DIRECTION BACKWARDS" when this is needed.
     */
    public static final boolean SERVO_REVERSED = AxonTurretController.SERVO_REVERSED;
    /** +1: turning LEFT makes the voltage go DOWN (measured); -1 when MIRRORED. */
    private static final double LEFT_SIGN = MIRRORED ? -1 : 1;
    /** One full servo turn spans this many volts. */
    public static final double FULL_TURN_VOLTS = 3.3;
    /** Aim / hold targets stay this far inside the stops. Hand control and power cut-off use the stops themselves. */
    public static final double STOP_MARGIN_DEG = 3.0;
    /** Near the back: stay on the current side unless the target is this far round the other way. */
    public static final double BACK_HYSTERESIS_DEG = 15.0;
    /** A re-zero only happens once the turret is slower than this (deg/s), so front is not taken while moving. */
    private static final double ZERO_MAX_SPEED = 10.0;
    private static final double ZERO_TIMEOUT_SEC = 1.0;
    /**
     * Encoder glitch filter: a reading that jumps more than GLITCH_BASE_DEG + MAX_TURRET_DPS * loop time from the last
     * one is ignored (the turret can't move that fast), for up to GLITCH_MAX_LOOPS loops in a row.
     */
    private static final double GLITCH_BASE_DEG = 10.0, MAX_TURRET_DPS = 1000.0;
    private static final int GLITCH_MAX_LOOPS = 3;
    private int glitchLoops = 0, glitchCount = 0;

    /** Turret degrees per volt: 360 deg of servo per FULL_TURN_VOLTS, then the 3.2 : 2.75 gearing. */
    private static final double DEG_PER_VOLT = 360.0 / FULL_TURN_VOLTS * AxonEncoder.TURRET_REVS_PER_SERVO_REV;
    /**
     * Volts turned LEFT from front past which a reading is really on the RIGHT side of the travel: the middle of the
     * unused gap between the left stop (MAX_DEG) and the right stop (MIN_DEG + one full servo turn).
     */
    private static final double WRAP_CUT_VOLTS =
            (MAX_DEG / DEG_PER_VOLT + (FULL_TURN_VOLTS + MIN_DEG / DEG_PER_VOLT)) / 2;

    private final CRServo servo;
    private final AnalogInput encoder;
    private final ElapsedTime clock = new ElapsedTime();

    private double volts;
    /** Encoder voltage at FRONT (set when zeroed). */
    private double frontVolts = Double.NaN;
    private double angle, lastAngle = Double.NaN, turretVel = 0;
    private double lastTime = Double.NaN, loopDt = 0.02;

    private double targetDeg = 0;
    private double lastError = Double.NaN, errorRate = 0, lastPower = 0;
    // ---- Per-OpMode overrides (NaN = use the shared AxonTurretController value). The TeleOp sets these; Autos don't. ----
    /** Stop correcting inside this error, degrees (shared: TOLERANCE_DEG). */
    public double toleranceDegOverride = Double.NaN;
    /** Damping gain (shared: KD). */
    public double kdOverride = Double.NaN;
    /** Smoothing of the error's rate for D, 0..1 (lower = smoother). Shared default 0.3. */
    public double errorRateSmoothing = 0.3;
    /**
     * REST ZONE: once a STILL target is reached (within the tolerance) the turret rests at 0 power and does not move
     * again until the error grows past this many degrees. Stops it hunting back and forth on encoder noise and the
     * servo's dead-zone push. NaN = off (correct whenever outside the tolerance).
     */
    public double restExitDeg = Double.NaN;
    private boolean resting = false;

    /** Each term can be switched off to tune them one at a time (the tuner does this). */
    public boolean useP = true, useD = true, useV = true, useS = true;
    private double p, d, v, s; // last terms, for telemetry

    private double prevHeading, prevHeadingTime, robotOmegaDeg = 0;
    private boolean hasPrevHeading = false;

    private boolean zeroPending = false;
    private double zeroStart;
    private int zeroCount = 0;
    private String zeroStatus;

    public AryanAxonTurret(HardwareMap hardwareMap) {
        servo = hardwareMap.get(CRServo.class, AxonTurretController.SERVO_NAME);
        servo.setDirection(SERVO_REVERSED != MIRRORED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        servo.setPower(0); // PWM on: the Axon wakes up and its 4th wire starts reporting the REAL position
        encoder = hardwareMap.get(AnalogInput.class, AxonEncoder.ENCODER_NAME);
        // NOT zeroed here: right after the first PWM signal the encoder voltage is not valid yet. update() zeroes once
        // the Axon has been awake WAKE_SEC and the voltage is steady.
        zeroStatus = "waking the Axon, zeroing in a moment - keep the turret FRONT and still";
        update();
    }

    /** True once the INIT zero has been taken (the turret will not move before that). */
    public boolean isZeroed() {
        return initZeroed;
    }

    /** Zero only after the Axon has had PWM this long, and the voltage has been steady for STEADY_SEC. */
    private static final double WAKE_SEC = 0.5, STEADY_SEC = 0.3, STEADY_VOLTS = 0.01;
    private boolean initZeroed = false;
    private double steadyRef = Double.NaN, steadySince = 0;

    private void serviceInitZero(double now) {
        if (initZeroed) return;
        if (Double.isNaN(steadyRef) || Math.abs(volts - steadyRef) > STEADY_VOLTS) {
            steadyRef = volts;
            steadySince = now;
            return;
        }
        if (now < WAKE_SEC || now - steadySince < STEADY_SEC) return;
        zeroNow();
        initZeroed = true;
        zeroStatus = String.format(java.util.Locale.US, "zeroed at INIT (%.3f V)", volts);
    }

    // ======================= READ (once per loop, after the bulk read) =======================
    public void update() {
        double now = clock.seconds();
        double dt = Double.isNaN(lastTime) ? 0 : now - lastTime;
        lastTime = now;
        loopDt = Range.clip(dt, 0.001, 0.1);

        volts = encoder.getVoltage();
        serviceInitZero(now);
        double raw = angleFromFront(volts);
        // GLITCH FILTER: where the encoder wraps 3.3 V <-> 0 V, the hub can catch a voltage in between, which reads as
        // a sudden jump of tens of degrees. The turret can't move that far in one loop, so keep the last reading
        // (for at most GLITCH_MAX_LOOPS loops in a row - after that the new reading is accepted as real).
        double maxJump = GLITCH_BASE_DEG + MAX_TURRET_DPS * Math.max(dt, 0);
        if (!Double.isNaN(lastAngle) && Math.abs(raw - lastAngle) > maxJump && glitchLoops < GLITCH_MAX_LOOPS) {
            glitchLoops++;
            glitchCount++;
            angle = lastAngle;
        } else {
            glitchLoops = 0;
            angle = raw;
        }

        if (!Double.isNaN(lastAngle) && dt > 1e-4) turretVel += 0.3 * ((angle - lastAngle) / dt - turretVel);
        lastAngle = angle;
    }

    public double angleDeg() {
        return angle;
    }

    /** How many encoder readings the glitch filter has thrown away since INIT. */
    public int glitchCount() {
        return glitchCount;
    }

    public String encoderText() {
        return String.format(java.util.Locale.US, "%.3f V", volts);
    }

    public double volts() {
        return volts;
    }

    public double power() {
        return lastPower;
    }

    public double velDeg() {
        return turretVel;
    }

    /** Turret degrees from FRONT for an encoder voltage (0 until zeroed). */
    private double angleFromFront(double v) {
        if (Double.isNaN(frontVolts)) return 0;
        double d = mod(LEFT_SIGN * (frontVolts - v), FULL_TURN_VOLTS); // volts turned LEFT from front
        if (d > WRAP_CUT_VOLTS) d -= FULL_TURN_VOLTS;                   // really turned RIGHT
        return d * DEG_PER_VOLT;
    }

    /** Right (clockwise) stop, deg from front. */
    public double minDeg() {
        return MIN_DEG;
    }

    /** Left (counter-clockwise) stop, deg from front. */
    public double maxDeg() {
        return MAX_DEG;
    }

    // ======================= MOTION =======================
    /** Point at a field position (robot pose inches / radians). Returns the target, deg. */
    public double aimAt(double x, double y, double heading, double goalX, double goalY) {
        return aimAt(x, y, heading, goalX, goalY, 0);
    }

    /** Like aimAt, plus offsetDeg (+ = further LEFT / counter-clockwise) on top of the computed aim. */
    public double aimAt(double x, double y, double heading, double goalX, double goalY, double offsetDeg) {
        targetDeg = chooseTarget(TurretController.desiredDeg(x, y, heading, goalX, goalY) + offsetDeg);
        // Robot turning counter-clockwise -> the turret must turn clockwise (relative to the robot) to stay on target
        drive(targetDeg, -robotOmegaDeg);
        return targetDeg;
    }

    /** Hold a robot-relative angle (turns WITH the robot, no robot-turn feedforward). Returns the target, deg. */
    public double holdDeg(double deg) {
        targetDeg = Range.clip(deg, minDeg() + STOP_MARGIN_DEG, maxDeg() - STOP_MARGIN_DEG);
        drive(targetDeg, 0);
        return targetDeg;
    }

    /** Follow a moving target (deg) that turns at rateDps (deg/s): the tuner's TRACK test, KV feedforward on. */
    public double track(double deg, double rateDps) {
        targetDeg = Range.clip(deg, minDeg() + STOP_MARGIN_DEG, maxDeg() - STOP_MARGIN_DEG);
        drive(targetDeg, rateDps);
        return targetDeg;
    }

    /** Raw power, no control and no slew (the tuner's KS finder). Never pushes further into a stop. */
    public void rawPower(double power) {
        if (!initZeroed) power = 0; // not zeroed yet: angle and stops are not known
        if (angle >= maxDeg() && power > 0) power = 0;
        if (angle <= minDeg() && power < 0) power = 0;
        lastError = Double.NaN;
        lastPower = power;
        servo.setPower(power);
    }

    /** Last terms: P (error), D (closing speed), V (feedforward), S (friction kick). */
    public String terms() {
        return String.format(java.util.Locale.US, "P %+.3f D %+.3f V %+.3f deadband %+.3f -> %+.3f", p, d, v, s, lastPower);
    }

    /** stick -1..1, + = counter-clockwise. Stops still apply. */
    public void manual(double stick) {
        lastError = Double.NaN;
        setPower(stick * AxonTurretController.MANUAL_POWER);
        targetDeg = angle;
    }

    public void stop() {
        lastError = Double.NaN;
        lastPower = 0;
        servo.setPower(0);
        targetDeg = angle;
    }

    /**
     * P on the error outside the tolerance + D on how fast the error changes + KV * how fast the target turns
     * (feedforward, deg/s) + KS friction kick while outside the tolerance. Gains: AxonTurretController.
     */
    private void drive(double target, double targetRateDps) {
        double error = target - angle;
        if (!Double.isNaN(lastError)) errorRate += errorRateSmoothing * ((error - lastError) / loopDt - errorRate);
        lastError = error;
        double tolerance = Double.isNaN(toleranceDegOverride) ? AxonTurretController.TOLERANCE_DEG : toleranceDegOverride;
        double kd = Double.isNaN(kdOverride) ? AxonTurretController.KD : kdOverride;
        // REST ZONE (if on): a still target that was reached stays "reached" until the error passes restExitDeg
        boolean stillTarget = Math.abs(targetRateDps) < 2.0;
        if (Double.isNaN(restExitDeg) || !stillTarget || Math.abs(error) > restExitDeg) resting = false;
        if (!Double.isNaN(restExitDeg) && stillTarget && Math.abs(error) <= tolerance) resting = true;
        if (resting) {
            p = d = v = s = 0;
            setPower(0);
            return;
        }
        double outside = Math.abs(error) - tolerance;
        p = useP && outside > 0 ? Math.signum(error) * AxonTurretController.KP * outside : 0;
        d = useD && outside > 0 ? kd * errorRate : 0;
        v = useV && Math.abs(targetRateDps) >= 2.0 ? AxonTurretController.KV * targetRateDps : 0;
        // DEADBAND: the Axon ignores anything below KS_LEFT / KS_RIGHT, so every real command is pushed past it.
        // (Inside the tolerance with a still target the command is 0 and the turret rests.)
        double u = p + d + v;
        s = useS && Math.abs(u) > 1e-4 ? (u > 0 ? AxonTurretController.KS_LEFT : -AxonTurretController.KS_RIGHT) : 0;
        setPower(Range.clip(u + s, -AxonTurretController.MAX_POWER, AxonTurretController.MAX_POWER));
    }

    /**
     * Never pushes further into a stop; ramps up gently (slew) from the deadband (not from 0, or the first loops of every
     * move would do nothing), stops instantly.
     */
    private void setPower(double power) {
        if (!initZeroed) power = 0; // not zeroed yet: angle and stops are not known
        if (angle >= maxDeg() && power > 0) power = 0;
        if (angle <= minDeg() && power < 0) power = 0;
        double maxStep = AxonTurretController.SLEW_PER_SEC * loopDt;
        if (power != 0) {
            double from = Math.signum(power) == Math.signum(lastPower) ? Math.abs(lastPower)
                    : (power > 0 ? AxonTurretController.KS_LEFT : AxonTurretController.KS_RIGHT);
            power = Math.signum(power) * Math.min(Math.abs(power), from + maxStep);
        }
        lastPower = power;
        servo.setPower(power);
    }

    /**
     * Of desired + k*360, the one inside the aim range closest to where the turret is. Near the back (both ends reach
     * about the same direction) it stays on its current side unless the target is BACK_HYSTERESIS_DEG round the other way.
     */
    private double chooseTarget(double desired) {
        double lo = minDeg() + STOP_MARGIN_DEG, hi = maxDeg() - STOP_MARGIN_DEG;
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double c = desired + 360.0 * k;
            if (c < lo || c > hi) continue;
            if (Double.isNaN(best) || Math.abs(c - angle) < Math.abs(best - angle)) best = c;
        }
        double nearEnd = Math.abs(angle - lo) < Math.abs(angle - hi) ? lo : hi;
        if (Double.isNaN(best)) return nearEnd; // in the gap behind: wait at the nearer end
        // Swinging all the way round for a target just past the end it is already at? Wait at that end instead.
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

    // ======================= ZERO (TeleOp INIT, or gamepad2 right stick click) =======================
    private void zeroNow() {
        frontVolts = volts;
        angle = 0;
        lastAngle = Double.NaN;
        lastError = Double.NaN;
        targetDeg = 0;
    }

    /** The encoder voltage that means "turret at FRONT" (NaN until zeroed). Auto saves it for the TeleOp. */
    public double frontVolts() {
        return frontVolts;
    }

    /**
     * AUTO -> TELEOP: use the auto's "front" voltage instead of zeroing at INIT, so the turret does NOT have to face
     * the front at INIT (it reads its real angle wherever the auto left it). Call right after the constructor.
     */
    public void startFromHandoff(double savedFrontVolts) {
        if (Double.isNaN(savedFrontVolts)) return;
        frontVolts = savedFrontVolts;
        initZeroed = true;
        angle = 0;
        lastAngle = Double.NaN;
        lastError = Double.NaN;
        zeroStatus = String.format(java.util.Locale.US, "FROM AUTO (front = %.3f V) - not re-zeroed at INIT", savedFrontVolts);
    }

    /** "The turret points at the FRONT right now." Zeroed as soon as it has stopped moving. */
    public void requestZero() {
        zeroPending = true;
        zeroStart = clock.seconds();
        zeroStatus = "stopping first...";
    }

    /** Call every loop after update(). True while a zero is in progress: do not command the turret this loop. */
    public boolean serviceZero() {
        if (!zeroPending) return false;
        stop();
        double waited = clock.seconds() - zeroStart;
        if (waited > 0.15 && Math.abs(turretVel) <= ZERO_MAX_SPEED) {
            zeroNow();
            zeroPending = false;
            zeroCount++;
            zeroStatus = String.format(java.util.Locale.US, "re-zeroed %d time(s) (%.3f V)", zeroCount, volts);
        } else if (waited > ZERO_TIMEOUT_SEC) {
            zeroPending = false;
            zeroStatus = "NOT zeroed - the turret was still moving, try again";
        }
        return true;
    }

    public String zeroStatus() {
        return zeroStatus;
    }

    // ======================= ROBOT TURN RATE (feedforward, and to skip blurry Limelight frames) =======================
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

    private static double mod(double a, double m) {
        double r = a % m;
        return r < 0 ? r + m : r;
    }
}
