package org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretConstants;

/**
 * Turret position controller for the turretFix OpModes (NOT TurretController). Everything is in ENCODER TICKS.
 *
 *   error = target - position                                     (ticks)
 *   P     = KP * error                                            power per tick of error
 *   I     = KI * (sum of error * dt), only within I_ZONE_TICKS     power per tick-second, capped at I_MAX_POWER
 *   D     = -KD * (turret speed - target speed)                   power per tick/s (brakes extra speed only)
 *   F     = KF * target speed                                     power per tick/s the TARGET is moving
 *   S     = KS * sign(error), while outside TOLERANCE_TICKS        static-friction kick
 *   inside TOLERANCE_TICKS with a still target -> power 0 (BRAKE holds)
 *   then capped at +/-MAX_POWER, then the BOUNDARIES (always, last):
 *     within EDGE_SLOW_TICKS of a hard stop: power TOWARD it scaled down (not below EDGE_MIN_POWER)
 *     at / past a hard stop: power toward it = 0 (moving back inward is never limited)
 *
 * TUNE these with "Turret Fix - PIDF Tuner": it prints a line you paste straight over the values below. Then set
 * TurretFixOdoAim.USE_PIDF = true to use them in the odometry aim TeleOp.
 */
public class TurretFixPidf {

    // ======================= COEFFICIENTS (paste the tuner's line here) =======================
    public static double KP = 0.01715;
    public static double KI = 0.0;
    public static double KD = 0.00099;
    public static double KF = 0.00111;
    public static double KS = 0.08272;
    public static double MAX_POWER = 0.5;
    public static double TOLERANCE_TICKS = 2;
    // ======================= less often changed =======================
    public static double I_ZONE_TICKS = 15;
    public static double I_MAX_POWER = 0.15;
    /** Target speeds above this are a jump (a new step), not tracking: F ignores them. */
    public static double MAX_TRACK_RATE_TPS = 400;
    public static double EDGE_SLOW_TICKS = 30;
    public static double EDGE_MIN_POWER = 0.08;

    /** Each term can be switched off to tune them one at a time (the tuner does this). */
    public boolean useP = true, useI = true, useD = true, useF = true, useS = true;

    private final ElapsedTime clock = new ElapsedTime();
    private double lastTime = Double.NaN, lastTarget = Double.NaN;
    private double targetRate = 0;   // ticks/s, filtered
    private double integral = 0;     // tick-seconds
    private double lastError = 0;
    // last terms, for telemetry
    private double p, i, d, f, s, out;
    private boolean edgeSlowed, edgeBlocked;

    /** Forget the integral and target speed (after a jump, a mode change or a re-zero). */
    public void reset() {
        lastTime = Double.NaN;
        lastTarget = Double.NaN;
        targetRate = 0;
        integral = 0;
    }

    /**
     * @param targetTicks where the turret should be (already inside the aim limits)
     * @param nowTicks    encoder position
     * @param velTps      encoder speed, ticks/s (motor.getVelocity())
     * @return motor power, boundaries already applied
     */
    public double update(double targetTicks, double nowTicks, double velTps) {
        return update(targetTicks, nowTicks, velTps, Double.NaN);
    }

    /** This controller's dead zone in ticks. NaN = TOLERANCE_TICKS (the tuned value). */
    public double tolerance = Double.NaN;

    /**
     * Same as above, but with the target's speed (ticks/s) supplied by the caller, e.g. worked out from the robot's
     * motion. NaN = estimate it by differentiating the target (the old way).
     */
    public double update(double targetTicks, double nowTicks, double velTps, double feedRateTps) {
        double now = clock.seconds();
        double dt = Double.isNaN(lastTime) ? 0 : Math.min(now - lastTime, 0.1);
        if (!Double.isNaN(feedRateTps)) {
            targetRate += 0.5 * (feedRateTps - targetRate); // light smoothing of the odometry velocity
        } else if (!Double.isNaN(lastTarget) && dt > 1e-4) {
            double rate = (targetTicks - lastTarget) / dt;
            if (Math.abs(rate) > MAX_TRACK_RATE_TPS) rate = 0;     // a step, not a moving target
            targetRate += 0.3 * (rate - targetRate);
        }
        lastTime = now;
        lastTarget = targetTicks;

        double error = targetTicks - nowTicks;
        if (Math.signum(error) != Math.signum(lastError)) integral = 0; // crossed the target: drop the wind-up
        lastError = error;
        if (Math.abs(error) < I_ZONE_TICKS) integral += error * dt;
        else integral = 0;
        if (KI > 0) integral = clip(integral, -I_MAX_POWER / KI, I_MAX_POWER / KI);

        p = useP ? KP * error : 0;
        i = useI ? KI * integral : 0;
        d = useD ? -KD * (velTps - targetRate) : 0;
        f = useF ? KF * targetRate : 0;
        boolean outside = Math.abs(error) > (Double.isNaN(tolerance) ? TOLERANCE_TICKS : tolerance);
        s = useS && outside ? Math.signum(error) * KS : 0;

        double power;
        if (!outside && Math.abs(targetRate) < 2.0) {
            power = 0; // there, and the target is still: rest (BRAKE)
            integral = 0;
        } else {
            power = p + i + d + f + s;
        }
        power = clip(power, -MAX_POWER, MAX_POWER);
        out = respectBoundaries(power, nowTicks);
        return out;
    }

    /** Power TOWARD a hard stop shrinks near it and is zero at / past it. Power back inward is never limited. */
    public double respectBoundaries(double power, double nowTicks) {
        double minStop = TurretConstants.HARD_MIN_DEG / 360.0 * TurretConstants.TICKS_PER_TURRET_REV;
        double maxStop = TurretConstants.HARD_MAX_DEG / 360.0 * TurretConstants.TICKS_PER_TURRET_REV;
        edgeSlowed = edgeBlocked = false;
        if (power == 0) return 0;
        double room = power > 0 ? maxStop - nowTicks : nowTicks - minStop;
        if (room <= 0) {
            edgeBlocked = true;
            return 0;
        }
        if (room < EDGE_SLOW_TICKS) {
            edgeSlowed = true;
            double limited = Math.max(EDGE_MIN_POWER, Math.abs(power) * room / EDGE_SLOW_TICKS);
            return Math.signum(power) * Math.min(Math.abs(power), limited);
        }
        return power;
    }

    /** Aim-limit target range in ticks (MIN_DEG .. MAX_DEG, inside the hard stops). */
    public static double minTargetTicks() {
        return TurretConstants.MIN_DEG / 360.0 * TurretConstants.TICKS_PER_TURRET_REV;
    }

    public static double maxTargetTicks() {
        return TurretConstants.MAX_DEG / 360.0 * TurretConstants.TICKS_PER_TURRET_REV;
    }

    public static double clipTarget(double ticks) {
        return clip(ticks, minTargetTicks(), maxTargetTicks());
    }

    /** One line to paste over the COEFFICIENTS block above. */
    public static String pasteLine() {
        return String.format(java.util.Locale.US,
                "KP = %.5f; KI = %.5f; KD = %.5f; KF = %.5f; KS = %.4f; MAX_POWER = %.2f; TOLERANCE_TICKS = %.0f;",
                KP, KI, KD, KF, KS, MAX_POWER, TOLERANCE_TICKS);
    }

    public String terms() {
        return String.format(java.util.Locale.US, "P %+.3f I %+.3f D %+.3f F %+.3f S %+.3f -> %+.3f%s",
                p, i, d, f, s, out, edgeBlocked ? " BLOCKED at stop" : edgeSlowed ? " SLOWED near stop" : "");
    }

    public double targetRateTps() {
        return targetRate;
    }

    private static double clip(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
