package org.firstinspires.ftc.teamcode.biobuzz.comp1.turret;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.biobuzz.util.BulkReader;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * ARYAN AXON TURRET AUTO TUNER: finds the AryanAxonTurret gains BY ITSELF (like Pedro's automatic tuners). Press START
 * on the Driver Station and keep hands off for about a minute. At the end telemetry shows a PASTE line: copy those
 * numbers into AxonTurretController (they are also applied live until the robot app restarts, and written to the
 * robot log as "TURRET AUTO TUNE").
 *
 * WHAT IT DOES (same order you would tune by hand):
 *   1. KS_LEFT / KS_RIGHT (deadband): from standstill, power creeps up until the turret moves 1 deg. 3 tries each way,
 *      the middle one is kept. This is the smallest power that moves the turret at all.
 *   2. KV (speed feedforward): spins the turret across its travel at 3 steady powers each way and measures the speed.
 *      KV = extra power (above the deadband) per deg/s.
 *   3. KP: 30 deg steps around the middle of the travel with no damping, raising KP until it overshoots / rings.
 *      Keeps 60% of the highest KP that was still clean (the classic "find the edge, back off" rule).
 *   4. KD: same steps at that KP, trying more and more damping; keeps the one that settles fastest with little
 *      overshoot.
 *   MAX_POWER, SLEW_PER_SEC and TOLERANCE_DEG are left as they are.
 *
 * BEFORE INIT: turret pointing straight out the robot FRONT (it is zeroed at INIT). Robot on the floor, STILL.
 * Nothing near the turret: it swings across almost its whole travel (-250 .. +70 deg).
 * gamepad1 B = ABORT (turret stops). Robot config: "TurretServo" (CR servo) + "TurretEncoder" (analog input).
 */
@TeleOp(name = "Aryan Axon Turret AUTO Tuner", group = "BioBuzz Tests")
public class AryanAxonTurretAutoTuner extends LinearOpMode {

    // ---- travel used (inside the -270 .. +90 stops) ----
    private static final double MID = -90.0;
    private static final double SWEEP_LOW = -250.0, SWEEP_HIGH = 70.0;
    // ---- 1. deadband ----
    private static final double KS_RAMP_PER_SEC = 0.03, KS_MAX = 0.40, KS_MOVE_DEG = 1.0;
    private static final int KS_TRIES = 3;
    // ---- 2. KV ----
    private static final double[] KV_EXTRA_POWERS = {0.10, 0.18, 0.26};
    private static final double KV_SETTLE_SEC = 0.25;
    // ---- 3./4. steps ----
    private static final double STEP_DEG = 30.0;
    private static final double STEP_DWELL_SEC = 1.6;
    private static final double SETTLE_BAND_DEG = 1.0, SETTLE_HOLD_SEC = 0.25;
    /** A KP is "clean" if a 30 deg step overshoots less than this and crosses the target at most twice. */
    private static final double KP_MAX_OVERSHOOT_DEG = 3.0;
    private static final double KP_START = 0.0008, KP_FACTOR = 1.3, KP_LIMIT = 0.02, KP_BACKOFF = 0.6;
    private static final double[] KD_TRIES = {0, 0.00003, 0.00006, 0.0001, 0.00015, 0.0002, 0.0003, 0.0004};
    /** KD pick: fastest settle among the ones that overshoot less than this. */
    private static final double KD_MAX_OVERSHOOT_DEG = 1.0;

    private AryanAxonTurret turret;
    private BulkReader bulk;
    private final ElapsedTime clock = new ElapsedTime();
    private final List<String> log = new ArrayList<>();
    private String stage = "";
    private boolean aborted = false;

    @Override
    public void runOpMode() {
        turret = new AryanAxonTurret(hardwareMap); // zeroes here: turret must face the FRONT
        bulk = new BulkReader(hardwareMap);

        while (opModeInInit()) {
            read();
            telemetry.addLine("AUTO TUNER: turret pointing out the robot FRONT? Robot STILL on the floor?");
            telemetry.addLine("Clear around the turret - it swings almost all the way round. Press START, hands off.");
            telemetry.addLine("gamepad1 B = abort.");
            telemetry.addData("Turret", "%+.1f°  (%.3f V)", turret.angleDeg(), turret.volts());
            telemetry.addData("Zero", turret.zeroStatus());
            telemetry.update();
        }
        if (isStopRequested()) return;

        double oldKp = AxonTurretController.KP, oldKd = AxonTurretController.KD, oldKv = AxonTurretController.KV;
        double oldKsL = AxonTurretController.KS_LEFT, oldKsR = AxonTurretController.KS_RIGHT;

        // 1. DEADBAND
        stage = "1/4 deadband (KS)";
        moveTo(MID);
        double[] left = new double[KS_TRIES], right = new double[KS_TRIES];
        for (int i = 0; i < KS_TRIES && ok(); i++) {
            left[i] = findDeadband(+1);
            right[i] = findDeadband(-1);
            moveTo(MID);
        }
        double ksLeft = median(left), ksRight = median(right);
        AxonTurretController.KS_LEFT = ksLeft;
        AxonTurretController.KS_RIGHT = ksRight;
        note(String.format(Locale.US, "KS_LEFT %.4f  KS_RIGHT %.4f  (tries L %s R %s)", ksLeft, ksRight,
                fmt(left), fmt(right)));

        // 2. KV
        stage = "2/4 speed feedforward (KV)";
        double sumUV = 0, sumVV = 0;
        for (double extra : KV_EXTRA_POWERS) {
            if (!ok()) break;
            moveTo(SWEEP_LOW + 10);
            double vL = sweep(+1, ksLeft + extra);
            moveTo(SWEEP_HIGH - 10);
            double vR = sweep(-1, ksRight + extra);
            if (vL > 1) { sumUV += extra * vL; sumVV += vL * vL; }
            if (vR > 1) { sumUV += extra * vR; sumVV += vR * vR; }
            note(String.format(Locale.US, "power +%.2f over deadband: left %.0f°/s, right %.0f°/s", extra, vL, vR));
        }
        double kv = sumVV > 0 ? sumUV / sumVV : oldKv;
        AxonTurretController.KV = kv;
        note(String.format(Locale.US, "KV %.6f", kv));

        // 3. KP (no damping)
        stage = "3/4 KP";
        AxonTurretController.KD = 0;
        moveTo(MID);
        double lastClean = Double.NaN;
        for (double kp = KP_START; kp <= KP_LIMIT && ok(); kp *= KP_FACTOR) {
            AxonTurretController.KP = kp;
            StepResult r = stepPair(String.format(Locale.US, "KP %.5f", kp));
            boolean clean = r.overshoot < KP_MAX_OVERSHOOT_DEG && r.crossings <= 2;
            note(String.format(Locale.US, "KP %.5f: %s", kp, r));
            if (clean) lastClean = kp;
            else if (!Double.isNaN(lastClean)) break; // found the edge
        }
        double kp = Double.isNaN(lastClean) ? oldKp : Math.max(KP_START, lastClean * KP_BACKOFF);
        if (!Double.isNaN(lastClean) && lastClean >= KP_LIMIT / KP_FACTOR) kp = lastClean; // never rang: keep the top
        AxonTurretController.KP = kp;
        note(String.format(Locale.US, "KP %.5f (60%% of the last clean %.5f)", kp, lastClean));

        // 4. KD
        stage = "4/4 KD";
        double bestKd = oldKd, bestSettle = Double.MAX_VALUE;
        for (double kd : KD_TRIES) {
            if (!ok()) break;
            AxonTurretController.KD = kd;
            StepResult r = stepPair(String.format(Locale.US, "KD %.5f", kd));
            note(String.format(Locale.US, "KD %.5f: %s", kd, r));
            if (r.overshoot < KD_MAX_OVERSHOOT_DEG && r.settle < bestSettle) {
                bestSettle = r.settle;
                bestKd = kd;
            }
        }
        AxonTurretController.KD = bestKd;
        note(String.format(Locale.US, "KD %.5f (settles in %.2f s)", bestKd,
                bestSettle == Double.MAX_VALUE ? Double.NaN : bestSettle));

        turret.stop();
        if (aborted) { // put the old gains back
            AxonTurretController.KP = oldKp;
            AxonTurretController.KD = oldKd;
            AxonTurretController.KV = oldKv;
            AxonTurretController.KS_LEFT = oldKsL;
            AxonTurretController.KS_RIGHT = oldKsR;
        }
        String paste = String.format(Locale.US,
                "KP = %.5f; KD = %.6f; KV = %.6f; KS_LEFT = %.4f, KS_RIGHT = %.4f;",
                AxonTurretController.KP, AxonTurretController.KD, AxonTurretController.KV,
                AxonTurretController.KS_LEFT, AxonTurretController.KS_RIGHT);
        if (!aborted) RobotLog.ii("TURRET AUTO TUNE", paste);

        while (opModeIsActive()) {
            read();
            turret.holdDeg(MID); // hold still with the new gains (try pushing it: it should come back cleanly)
            telemetry.addLine(aborted ? "ABORTED - old gains put back" : "DONE. Copy into AxonTurretController:");
            if (!aborted) telemetry.addLine(paste);
            telemetry.addLine("(applied live until the robot app restarts; holding -90 now - nudge it to feel it)");
            telemetry.addLine("--- log ---");
            for (String line : log) telemetry.addLine(line);
            telemetry.update();
        }
        turret.stop();
    }

    // ======================= STAGES =======================

    /** Power creeps up from 0 (dir +1 = left) until the turret has moved KS_MOVE_DEG. Returns that power. */
    private double findDeadband(int dir) {
        waitStill();
        double start = turret.angleDeg(), power = 0;
        ElapsedTime t = new ElapsedTime();
        double last = 0;
        while (ok() && power < KS_MAX) {
            read();
            double now = t.seconds();
            power += KS_RAMP_PER_SEC * (now - last);
            last = now;
            if (Math.abs(turret.angleDeg() - start) >= KS_MOVE_DEG) break;
            turret.rawPower(dir * power);
            show(String.format(Locale.US, "deadband %s: power %.3f", dir > 0 ? "LEFT" : "RIGHT", power));
        }
        turret.rawPower(0);
        return power;
    }

    /** Constant power across the travel; returns the average speed (deg/s) once it has got going. */
    private double sweep(int dir, double power) {
        waitStill();
        ElapsedTime t = new ElapsedTime();
        double end = dir > 0 ? SWEEP_HIGH : SWEEP_LOW;
        double sum = 0;
        int n = 0;
        while (ok()) {
            read();
            double a = turret.angleDeg();
            if (dir > 0 ? a >= end : a <= end) break;
            if (t.seconds() > 4.0) break; // too slow to cross: use what we have
            turret.rawPower(dir * power);
            if (t.seconds() > KV_SETTLE_SEC) {
                sum += Math.abs(turret.velDeg());
                n++;
            }
            show(String.format(Locale.US, "sweep %s at power %.2f: %.0f°/s", dir > 0 ? "LEFT" : "RIGHT", power,
                    turret.velDeg()));
        }
        turret.rawPower(0);
        return n > 0 ? sum / n : 0;
    }

    private static class StepResult {
        double overshoot, settle;
        int crossings;

        @Override
        public String toString() {
            return String.format(Locale.US, "overshoot %.1f°, settle %s, crossed %d",
                    overshoot, settle == Double.MAX_VALUE ? "never" : String.format(Locale.US, "%.2fs", settle),
                    crossings);
        }
    }

    /** MID -> MID+30 -> MID (two steps). Worst overshoot / crossings, average settle time (MAX_VALUE if never). */
    private StepResult stepPair(String label) {
        StepResult a = step(MID + STEP_DEG, label + " step +30");
        StepResult b = step(MID, label + " step -30");
        StepResult r = new StepResult();
        r.overshoot = Math.max(a.overshoot, b.overshoot);
        r.crossings = Math.max(a.crossings, b.crossings);
        r.settle = (a.settle == Double.MAX_VALUE || b.settle == Double.MAX_VALUE)
                ? Double.MAX_VALUE : (a.settle + b.settle) / 2;
        return r;
    }

    private StepResult step(double target, String label) {
        StepResult r = new StepResult();
        double from = turret.angleDeg();
        double dir = Math.signum(target - from);
        ElapsedTime t = new ElapsedTime();
        double inBandSince = Double.NaN, lastSign = Math.signum(target - from);
        r.settle = Double.MAX_VALUE;
        while (ok() && t.seconds() < STEP_DWELL_SEC) {
            read();
            turret.holdDeg(target);
            double err = target - turret.angleDeg();
            r.overshoot = Math.max(r.overshoot, -dir * err); // past the target in the step's direction
            double sign = Math.signum(err);
            if (sign != 0 && sign != lastSign && Math.abs(err) > 0.3) {
                r.crossings++;
                lastSign = sign;
            }
            if (Math.abs(err) <= SETTLE_BAND_DEG) {
                if (Double.isNaN(inBandSince)) inBandSince = t.seconds();
            } else {
                inBandSince = Double.NaN;
            }
            show(String.format(Locale.US, "%s: error %+.1f°", label, err));
        }
        if (!Double.isNaN(inBandSince) && t.seconds() - inBandSince >= SETTLE_HOLD_SEC) r.settle = inBandSince;
        return r;
    }

    // ======================= HELPERS =======================

    /** Gets near a position with a gentle fixed power (works even with bad gains). */
    private void moveTo(double deg) {
        ElapsedTime t = new ElapsedTime();
        while (ok() && t.seconds() < 5.0) {
            read();
            double err = deg - turret.angleDeg();
            if (Math.abs(err) < 3.0) break;
            double p = Math.min(0.30, 0.08 + 0.004 * Math.abs(err));
            turret.rawPower(Math.signum(err) * p);
            show(String.format(Locale.US, "moving to %.0f° (now %+.1f°)", deg, turret.angleDeg()));
        }
        turret.rawPower(0);
        waitStill();
    }

    private void waitStill() {
        ElapsedTime t = new ElapsedTime();
        while (ok() && t.seconds() < 1.0) {
            read();
            turret.rawPower(0);
            if (t.seconds() > 0.3 && Math.abs(turret.velDeg()) < 2.0) break;
        }
    }

    private void read() {
        bulk.update();
        turret.update();
    }

    private boolean ok() {
        if (gamepad1.b) aborted = true;
        return opModeIsActive() && !aborted;
    }

    private void note(String line) {
        log.add(line);
        RobotLog.ii("TURRET AUTO TUNE", line);
    }

    private void show(String now) {
        telemetry.addData("Stage", stage);
        telemetry.addData("Now", now);
        telemetry.addData("Turret", "%+.1f°  %.0f°/s", turret.angleDeg(), turret.velDeg());
        telemetry.addLine("gamepad1 B = abort");
        for (String line : log) telemetry.addLine(line);
        telemetry.update();
    }

    private static double median(double[] v) {
        double[] c = v.clone();
        Arrays.sort(c);
        return c[c.length / 2];
    }

    private static String fmt(double[] v) {
        StringBuilder b = new StringBuilder();
        for (double x : v) b.append(String.format(Locale.US, "%.3f ", x));
        return b.toString().trim();
    }
}
