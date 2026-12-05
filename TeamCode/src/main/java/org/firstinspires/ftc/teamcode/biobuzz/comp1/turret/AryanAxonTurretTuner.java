package org.firstinspires.ftc.teamcode.biobuzz.comp1.turret;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.biobuzz.util.BulkReader;

import java.util.ArrayDeque;
import java.util.Locale;

/**
 * ARYAN AXON TURRET TUNER (same idea as "Turret Fix - PIDF Tuner", for the Axon servo turret): tune the gains
 * AryanAxonTurret uses (in AxonTurretController) live, one at a time, robot standing still. Telemetry prints a line
 * ("PASTE") to copy over the gains in AxonTurretController. Everything is in DEGREES; + = counter-clockwise (left).
 *
 *   power = P + D + V + S, capped at MAX_POWER, ramped up at SLEW_PER_SEC
 *     P = KP * (error beyond TOLERANCE_DEG)          D = KD * how fast the error changes (brakes the approach)
 *     V = KV * how fast the target turns (deg/s)
 *     then any non-zero command is pushed past the Axon's deadband: + KS_LEFT (turning left) / - KS_RIGHT (right)
 *   In the TeleOp, V cancels the robot's own turning during auto aim.
 *
 * STOPS: AryanAxonTurret's, -270 (right) .. +90 (left) from front; targets stay 3 deg inside, power never pushes past.
 * The STEP and TRACK tests run around the MIDDLE of that travel (-90 = pointing out the robot's right side).
 *
 * BEFORE INIT: turret pointing straight out the robot FRONT (it is zeroed at INIT). Robot still; only the turret moves.
 * Robot config: "TurretServo" = Continuous Rotation Servo, "TurretEncoder" = Analog Input.
 *
 * gamepad1
 *   TESTS
 *     START  - DEADBAND finder: power creeps up each way (from standstill) until the turret moves 1 deg ->
 *              KS_LEFT / KS_RIGHT (applied). Also checks the servo direction.
 *     A      - STEP test on/off: target mid -> mid+size -> mid -> mid-size ... every 2 s, mid = -90 (KP, KD)
 *     X      - TRACK test on/off: target sweeps back and forth at a steady speed (KV)
 *     Y      - step size (5, 15, 45, 120 deg) or, in TRACK, sweep speed (45, 90, 180 deg/s)
 *     B      - stop the test, hold 0         left stick X (while holding) - turn by hand (stops apply)
 *     BACK   - clear the results
 *   GAINS
 *     dpad left / right - select     dpad up / down - change by the factor     right bumper - factor (1/5/10/25 %)
 *     left bumper       - selected TERM on/off (tune P alone, then add D, ...)
 *
 * ORDER: (1) START, it sets KS_LEFT / KS_RIGHT. (2) P only: 5 and 15 deg steps,
 * raise KP until it gets there fast; ringing -> back off. (3) add D on 45 / 120 deg steps until no overshoot.
 * (4) MAX_POWER / SLEW_PER_SEC if big swings are too violent or too slow. (5) TRACK: raise KV until "lag" is ~0 while
 * it sweeps. (6) copy PASTE into AxonTurretController.
 */
@TeleOp(name = "Aryan Axon Turret Tuner", group = "BioBuzz Tests")
public class AryanAxonTurretTuner extends LinearOpMode {

    private static final double[] STEP_SIZES = {5, 15, 45, 120};
    private static final double[] TRACK_RATES = {45, 90, 180};
    private static final double STEP_DWELL_SEC = 2.0;
    private static final double SETTLE_HOLD_SEC = 0.25;
    private static final double STEADY_WINDOW_SEC = 0.5;
    /** Middle of the travel (-270 .. +90): the step and track tests are centered here. */
    private static final double MID = (AryanAxonTurret.MIN_DEG + AryanAxonTurret.MAX_DEG) / 2;
    private static final double TRACK_LOW = MID - 120, TRACK_HIGH = MID + 120; // deg, well inside the stops
    private static final double[] FACTORS = {0.01, 0.05, 0.10, 0.25};
    private static final String[] NAMES = {"KP", "KD", "KV", "KS_LEFT", "KS_RIGHT", "TOLERANCE_DEG", "MAX_POWER",
            "SLEW_PER_SEC"};
    /** Starting value when a gain at 0 is raised. */
    private static final double[] SEEDS = {0.005, 0.0001, 0.0005, 0.02, 0.02, 0.5, 0.3, 2.0};
    private static final double NUDGE_POWER = 0.2;
    // KS finder
    private static final double KS_RAMP_PER_SEC = 0.03, KS_MAX = 0.4, KS_MOVE_DEG = 1.0;
    /**
     * Before each ramp the turret must be still: its angle stays within KS_STILL_DEG for KS_STILL_SEC. After
     * KS_WAIT_MAX_SEC (power is 0, so it has stopped) the ramp starts anyway.
     */
    private static final double KS_STILL_DEG = 0.75, KS_STILL_SEC = 0.4, KS_WAIT_MAX_SEC = 2.0;

    private enum Mode { HOLD, STEP, TRACK, KS_FIND }

    private AryanAxonTurret turret;
    private Mode mode = Mode.HOLD;
    private double target = 0;
    private int sel = 0, factorIdx = 2, stepIdx = 1, rateIdx = 1;

    // step test
    private int stepPhase = 0;
    private double stepStart = 0, stepFrom = 0, stepTo = 0;
    private double rise90 = Double.NaN, inBandSince = Double.NaN, maxOver = 0, ssSum = 0, ssMax = 0;
    private int ssN = 0, crossings = 0, lastSign = 0;
    private final ArrayDeque<String> results = new ArrayDeque<>();
    // track test
    private int trackDir = 1;
    private double lagSum = 0, absSum = 0;
    private int trackN = 0;
    // KS finder
    private int ksDir = 0;
    private double ksPower = 0, ksStart = 0, ksPos = Double.NaN, ksNeg = Double.NaN, ksStillFor = 0;
    private double ksStillRef = Double.NaN, ksWaitedFor = 0;
    private boolean ksWaiting = true;
    private String ksStatus = "not run (START)";

    @Override
    public void runOpMode() {
        turret = new AryanAxonTurret(hardwareMap); // zeroes here: turret must face the FRONT
        BulkReader bulk = new BulkReader(hardwareMap);
        ElapsedTime clock = new ElapsedTime();

        while (opModeInInit()) {
            bulk.update();
            turret.update();
            telemetry.addLine("Turret pointing out the robot FRONT? (zeroed at INIT - re-INIT if not) Robot still?");
            telemetry.addData("Turret", "%+.1f°  (%.3f V)   stops %+.1f° .. %+.1f°", turret.angleDeg(), turret.volts(),
                    turret.minDeg(), turret.maxDeg());
            telemetry.addData("TURRET ZERO", turret.zeroStatus());
            telemetry.update();
        }

        clock.reset();
        double lastT = 0;
        while (opModeIsActive()) {
            bulk.update();
            turret.update();
            double t = clock.seconds();
            double dt = Math.min(t - lastT, 0.1);
            lastT = t;
            double now = turret.angleDeg();

            buttons(t, now);

            switch (mode) {
                case KS_FIND:
                    ksFinder(dt, now);
                    break;
                case STEP:
                    if (t - stepStart >= STEP_DWELL_SEC) {
                        finishStep();
                        stepPhase = (stepPhase + 1) % 4;
                        startStep(t, now);
                    }
                    turret.holdDeg(target);
                    measureStep(t, now);
                    break;
                case TRACK:
                    double rate = TRACK_RATES[rateIdx];
                    target += trackDir * rate * dt;
                    boolean turning = false;
                    if (target >= TRACK_HIGH) { target = TRACK_HIGH; trackDir = -1; turning = true; }
                    if (target <= TRACK_LOW) { target = TRACK_LOW; trackDir = 1; turning = true; }
                    turret.track(target, turning ? 0 : trackDir * rate);
                    // Measure only in the middle of a sweep (it needs a moment to catch up after each turnaround)
                    if (Math.abs(target - MID) < 0.6 * (TRACK_HIGH - MID)) {
                        double err = target - now;
                        lagSum += err * trackDir;
                        absSum += Math.abs(err);
                        trackN++;
                    }
                    break;
                case HOLD:
                default:
                    double stick = -gamepad1.left_stick_x;
                    if (Math.abs(stick) > 0.1) {
                        turret.rawPower(stick * NUDGE_POWER);
                        target = now; // hold where you leave it
                    } else {
                        turret.holdDeg(target);
                    }
                    break;
            }
            telemetry(now);
        }
        turret.stop();
    }

    // ======================= BUTTONS =======================
    private void buttons(double t, double now) {
        if (gamepad1.aWasPressed()) {
            if (mode == Mode.STEP) toHold(0);
            else {
                mode = Mode.STEP;
                stepPhase = 0;
                startStep(t, now);
            }
        }
        if (gamepad1.xWasPressed()) {
            if (mode == Mode.TRACK) toHold(0);
            else {
                mode = Mode.TRACK;
                target = Math.max(TRACK_LOW, Math.min(TRACK_HIGH, now));
                trackDir = 1;
                clearTrack();
            }
        }
        if (gamepad1.yWasPressed()) {
            if (mode == Mode.TRACK) {
                rateIdx = (rateIdx + 1) % TRACK_RATES.length;
                clearTrack();
            } else stepIdx = (stepIdx + 1) % STEP_SIZES.length;
        }
        if (gamepad1.bWasPressed()) toHold(0);
        if (gamepad1.backWasPressed()) {
            results.clear();
            clearTrack();
        }
        if (gamepad1.startWasPressed()) {
            mode = Mode.KS_FIND;
            ksPos = ksNeg = Double.NaN;
            ksDir = now > MID ? -1 : 1; // toward the middle of the travel first
            ksPower = 0;
            ksWaiting = true;
            ksStillFor = 0;
            ksStillRef = Double.NaN;
            ksWaitedFor = 0;
            ksStatus = "waiting for the turret to be still";
        }

        if (gamepad1.rightBumperWasPressed()) factorIdx = (factorIdx + 1) % FACTORS.length;
        if (gamepad1.dpadRightWasPressed()) sel = (sel + 1) % NAMES.length;
        if (gamepad1.dpadLeftWasPressed()) sel = (sel + NAMES.length - 1) % NAMES.length;
        if (gamepad1.dpadUpWasPressed()) scale(1 + FACTORS[factorIdx]);
        if (gamepad1.dpadDownWasPressed()) scale(1 / (1 + FACTORS[factorIdx]));
        if (gamepad1.leftBumperWasPressed()) toggleTerm();
    }

    private void toHold(double at) {
        mode = Mode.HOLD;
        target = at;
    }

    private void clearTrack() {
        lagSum = absSum = 0;
        trackN = 0;
    }

    private static double get(int i) {
        switch (i) {
            case 0: return AxonTurretController.KP;
            case 1: return AxonTurretController.KD;
            case 2: return AxonTurretController.KV;
            case 3: return AxonTurretController.KS_LEFT;
            case 4: return AxonTurretController.KS_RIGHT;
            case 5: return AxonTurretController.TOLERANCE_DEG;
            case 6: return AxonTurretController.MAX_POWER;
            default: return AxonTurretController.SLEW_PER_SEC;
        }
    }

    private void scale(double f) {
        double v = get(sel);
        v = (v <= 0 && f > 1) ? SEEDS[sel] : v * f;
        switch (sel) {
            case 0: AxonTurretController.KP = v; break;
            case 1: AxonTurretController.KD = v; break;
            case 2: AxonTurretController.KV = v; break;
            case 3: AxonTurretController.KS_LEFT = Math.min(v, 0.4); break;
            case 4: AxonTurretController.KS_RIGHT = Math.min(v, 0.4); break;
            case 5: AxonTurretController.TOLERANCE_DEG = Math.round(v * 20) / 20.0; break; // 0.05 deg steps
            case 6: AxonTurretController.MAX_POWER = Math.min(v, 1.0); break;
            default: AxonTurretController.SLEW_PER_SEC = v; break;
        }
    }

    private void toggleTerm() {
        switch (sel) {
            case 0: turret.useP = !turret.useP; break;
            case 1: turret.useD = !turret.useD; break;
            case 2: turret.useV = !turret.useV; break;
            case 3: case 4: turret.useS = !turret.useS; break; // the deadband push, both ways
            default: break; // TOLERANCE / MAX_POWER / SLEW are limits, not terms
        }
    }

    private boolean termOn(int i) {
        switch (i) {
            case 0: return turret.useP;
            case 1: return turret.useD;
            case 2: return turret.useV;
            case 3: case 4: return turret.useS;
            default: return true;
        }
    }

    // ======================= STEP TEST =======================
    private void startStep(double t, double now) {
        int[] seq = {1, 0, -1, 0};
        stepFrom = now;
        stepTo = MID + seq[stepPhase] * STEP_SIZES[stepIdx];
        target = stepTo;
        stepStart = t;
        rise90 = inBandSince = Double.NaN;
        maxOver = ssSum = ssMax = 0;
        ssN = crossings = lastSign = 0;
    }

    private void measureStep(double t, double now) {
        double el = t - stepStart, size = stepTo - stepFrom, err = stepTo - now;
        if (Math.abs(size) > 0.5) {
            if (Double.isNaN(rise90) && (now - stepFrom) / size >= 0.9) rise90 = el;
            maxOver = Math.max(maxOver, (now - stepTo) * Math.signum(size));
        }
        double band = Math.max(AxonTurretController.TOLERANCE_DEG, 0.5);
        int sgn = Math.abs(err) > band ? (int) Math.signum(err) : 0;
        if (sgn != 0) {
            if (lastSign != 0 && sgn != lastSign) crossings++;
            lastSign = sgn;
            inBandSince = Double.NaN;
        } else if (Double.isNaN(inBandSince)) inBandSince = el;
        if (el >= STEP_DWELL_SEC - STEADY_WINDOW_SEC) {
            ssSum += Math.abs(err);
            ssMax = Math.max(ssMax, Math.abs(err));
            ssN++;
        }
    }

    private void finishStep() {
        boolean settled = !Double.isNaN(inBandSince) && STEP_DWELL_SEC - inBandSince >= SETTLE_HOLD_SEC;
        results.addFirst(String.format(Locale.US, "%+4.0f° | rise %s | settle %s | over %.1f° | rings %d | ss %.1f/%.1f°",
                stepTo - stepFrom, Double.isNaN(rise90) ? "--" : String.format(Locale.US, "%.2fs", rise90),
                settled ? String.format(Locale.US, "%.2fs", inBandSince) : "--", Math.max(0, maxOver), crossings,
                ssN == 0 ? 0 : ssSum / ssN, ssMax));
        while (results.size() > 6) results.removeLast();
    }

    // ======================= DEADBAND (KS) FINDER =======================
    private void ksFinder(double dt, double now) {
        if (ksWaiting) {                       // start every ramp from standstill (no coasting from the last one)
            turret.rawPower(0);
            // "Still" = the ANGLE stays within KS_STILL_DEG for KS_STILL_SEC. (Not the speed: the speed is the change in a
            // noisy analog angle divided by a ~10 ms loop, so it jumps by tens of deg/s even when nothing moves.)
            ksWaitedFor += dt;
            if (Double.isNaN(ksStillRef) || Math.abs(now - ksStillRef) > KS_STILL_DEG) {
                ksStillRef = now;
                ksStillFor = 0;
            } else ksStillFor += dt;
            boolean timedOut = ksWaitedFor >= KS_WAIT_MAX_SEC; // power is 0 - it is not going anywhere by itself
            if (ksStillFor >= KS_STILL_SEC || timedOut) {
                ksWaiting = false;
                ksPower = 0;
                ksStart = now;
                ksStatus = "ramping " + (ksDir > 0 ? "+ (left)" : "- (right)") + (timedOut ? " (angle reading noisy)" : "");
            }
            return;
        }
        ksPower += KS_RAMP_PER_SEC * dt;
        if (ksPower > KS_MAX) {
            ksStatus = "FAILED: no movement " + (ksDir > 0 ? "+" : "-") + " up to " + KS_MAX;
            turret.rawPower(0);
            toHold(now);
            return;
        }
        double moved = now - ksStart;
        if (Math.abs(moved) >= KS_MOVE_DEG) {
            turret.rawPower(0);
            if (Math.signum(moved) != ksDir) {
                ksStatus = "SERVO DIRECTION BACKWARDS: + power turned it " + (moved > 0 ? "LEFT" : "RIGHT")
                        + " the wrong way. Flip AryanAxonTurret.SERVO_REVERSED";
                toHold(now);
                return;
            }
            if (ksDir > 0) ksPos = ksPower;
            else ksNeg = ksPower;
            if (Double.isNaN(ksPos) || Double.isNaN(ksNeg)) {
                ksDir = -ksDir;
                ksWaiting = true;
                ksStillFor = 0;
                ksStillRef = Double.NaN;
                ksWaitedFor = 0;
                ksStatus = "waiting for the turret to be still";
                return;
            }
            AxonTurretController.KS_LEFT = ksPos;
            AxonTurretController.KS_RIGHT = ksNeg;
            ksStatus = String.format(Locale.US, "done: KS_LEFT %.3f  KS_RIGHT %.3f (applied)", ksPos, ksNeg);
            toHold(now);
            return;
        }
        turret.rawPower(ksDir * ksPower);
    }

    // ======================= TELEMETRY =======================
    private void telemetry(double now) {
        telemetry.addData("Mode", "%s%s", mode, mode == Mode.STEP ? String.format(Locale.US, " (size %.0f°, Y)", STEP_SIZES[stepIdx])
                : mode == Mode.TRACK ? String.format(Locale.US, " (%.0f°/s, Y)", TRACK_RATES[rateIdx]) : "");
        telemetry.addData("Turret", "%+.1f°  target %+.1f°  error %+.1f°  speed %.0f°/s  (%.3f V)  glitches %d", now,
                target, target - now, turret.velDeg(), turret.volts(), turret.glitchCount());
        telemetry.addData("Terms", turret.terms());
        telemetry.addLine("--- GAINS (dpad L/R select, U/D change, RB factor, LB term on/off) ---");
        telemetry.addData("Factor", "%.0f%%", FACTORS[factorIdx] * 100);
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addData((i == sel ? "> " : "   ") + NAMES[i], "%.5f%s", get(i), termOn(i) ? "" : "   (OFF)");
        }
        telemetry.addData("Deadband finder (START)", ksStatus);
        if (mode == Mode.TRACK || trackN > 0) {
            telemetry.addData("TRACK", trackN == 0 ? "sweeping..." : String.format(Locale.US,
                    "lag %+.1f° (raise KV if +, lower if -), |error| %.1f°", lagSum / trackN, absSum / trackN));
        }
        telemetry.addLine("--- STEPS (newest first, BACK clear) ---");
        for (String r : results) telemetry.addLine(r);
        telemetry.addLine("--- PASTE into AxonTurretController ---");
        telemetry.addLine(String.format(Locale.US,
                "KP = %.5f; KD = %.5f; KV = %.5f; KS_LEFT = %.4f; KS_RIGHT = %.4f; TOLERANCE_DEG = %.2f; MAX_POWER = %.2f; SLEW_PER_SEC = %.1f;",
                AxonTurretController.KP, AxonTurretController.KD, AxonTurretController.KV,
                AxonTurretController.KS_LEFT, AxonTurretController.KS_RIGHT,
                AxonTurretController.TOLERANCE_DEG, AxonTurretController.MAX_POWER, AxonTurretController.SLEW_PER_SEC));
        telemetry.update();
    }
}
