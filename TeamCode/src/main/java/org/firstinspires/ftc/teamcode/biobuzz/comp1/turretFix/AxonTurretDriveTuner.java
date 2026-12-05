package org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.pedro.Constants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.AryanAxonTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.AxonTurretController;
import org.firstinspires.ftc.teamcode.biobuzz.util.BulkReader;

import java.util.Locale;

/**
 * AXON TURRET TUNER, DRIVE VERSION: tunes the gains Aryan's TeleOp uses (AxonTurretController, through AryanAxonTurret)
 * with the robot DRIVING, so the turret is tested the way it is used in a match. Every result is a running average
 * that RESETS BY ITSELF whenever a gain changes, so what you read always belongs to the gains on screen. A HINT line
 * says which gain to change next.
 *
 * TESTS
 *   AUTO  (gp1 START, robot still, ~10 s): spins the turret at two powers each way and fits power = KS + KV * speed.
 *         Sets KS_LEFT, KS_RIGHT and KV in one go (and catches a backwards servo).
 *   STEP  (gp1 X, robot still): steps around the middle of the travel every 1.5 s -> rise, overshoot, settle, steady error.
 *         Tunes KP (speed / steady error) and KD (overshoot).
 *   LOCK  (gp1 A, DRIVE AND SPIN): the turret holds the field direction it pointed at when you pressed A, like auto aim.
 *         Error is split into robot TURNING and robot STILL. Turning lag tunes KV; still error tunes KP / KS / tolerance.
 *
 * BEFORE INIT: turret pointing straight out the robot FRONT (zeroed at INIT), robot still while the Pinpoint calibrates.
 * Robot config: "TurretServo" = Continuous Rotation Servo, "TurretEncoder" = Analog Input, Pedro drive + Pinpoint.
 *
 * gamepad1 (driver)
 *   left stick / right stick X - drive / turn (robot-centric)     right bumper - slow
 *   A - LOCK on/off     X - STEP on/off     Y - step size (5 / 15 / 45 / 120 deg)     START - AUTO
 *   B - HOLD front (0)  left / right trigger - turn the turret by hand (HOLD)          BACK - clear results
 * gamepad2 (tuner)
 *   dpad left / right - select gain        dpad up / down - change it by the step     bumpers - step 1 / 5 / 10 / 25 %
 *   A - selected term on / off (KP, KD, KV, KS)   BACK - UNDO every gain to the values at START   right stick click - re-zero
 *
 * When happy, copy the PASTE line into AxonTurretController (the values here are lost when the OpMode stops).
 */
@TeleOp(name = "Axon Turret Drive Tuner", group = "BioBuzz Tests")
public class AxonTurretDriveTuner extends LinearOpMode {

    // ---------------- travel ----------------
    private static final double LO = AryanAxonTurret.MIN_DEG + AryanAxonTurret.STOP_MARGIN_DEG;
    private static final double HI = AryanAxonTurret.MAX_DEG - AryanAxonTurret.STOP_MARGIN_DEG;
    /** Middle of the travel (-90 = out the robot's right side): STEP and AUTO run around here, far from the stops. */
    private static final double MID = (AryanAxonTurret.MIN_DEG + AryanAxonTurret.MAX_DEG) / 2;

    // ---------------- STEP ----------------
    private static final double[] STEP_SIZES = {5, 15, 45, 120};
    private static final double STEP_DWELL_SEC = 1.5, SETTLE_HOLD_SEC = 0.3, STEADY_SEC = 0.4;

    // ---------------- LOCK ----------------
    /** Robot turning faster than this (deg/s) counts as TURNING. */
    private static final double TURNING_DPS = 20;

    // ---------------- AUTO ----------------
    private static final double[] AUTO_POWERS = {0.15, 0.30};
    /** Each run starts RUN_UP deg before the timed window and is timed across MID +/- WINDOW_HALF. */
    private static final double RUN_UP = 80, WINDOW_HALF = 30;
    private static final double AUTO_GOTO_TIMEOUT = 3.0, AUTO_RUN_TIMEOUT = 2.5;

    // ---------------- gains ----------------
    private static final String[] NAMES = {"KP", "KD", "KV", "KS_LEFT", "KS_RIGHT", "TOLERANCE", "MAX_POWER", "SLEW"};
    private static final String[] FORMATS = {"%.5f", "%.5f", "%.5f", "%.4f", "%.4f", "%.2f°", "%.2f", "%.2f/s"};
    /** Starting value when a gain at 0 is raised. */
    private static final double[] SEEDS = {0.002, 0.0001, 0.0005, 0.02, 0.02, 0.25, 0.3, 2.0};
    private static final double[] STEP_PCT = {1, 5, 10, 25};

    // ---------------- drive feel (same as the TeleOps) ----------------
    private static final double SLOW_SCALE = 0.4;
    private static final double TURN_POWER = 3.0, TURN_MAX = 0.9, TURN_DEADBAND = 0.05;
    private static final double DRIVE_EXPO = 0.4, DRIVE_DEADBAND = 0.05;

    private enum Mode { HOLD, LOCK, STEP, AUTO }

    private AryanAxonTurret turret;
    private final ElapsedTime clock = new ElapsedTime();
    private Mode mode = Mode.HOLD;
    private double target = 0, targetRate = 0, angle = 0, heading = 0, lastT = 0;
    private int sel = 0, pctIdx = 1, stepIdx = 1;
    private double[] startGains;

    // LOCK
    private double lockFieldDeg = 0;
    private final Acc turning = new Acc(), still = new Acc();

    // STEP (current step + running averages)
    private int stepPhase = 0;
    private double stepStart, stepFrom, stepTo, rise90, inBandSince, maxOver, ssSum;
    private int ssN, rings, lastSign;
    private int stepsN = 0, settledN = 0;
    private double riseSum = 0, overSum = 0, settleSum = 0, steadySum = 0;
    private String lastStep = "-";

    // AUTO
    private int autoRun = 0;          // 0..3: (power 0, left) (power 0, right) (power 1, left) (power 1, right)
    private boolean autoRunning = false;
    private double autoPhaseStart, autoStillFor, autoStillRef = Double.NaN, prevA, prevT, tIn;
    private final double[][] autoSpeed = new double[2][2]; // [power][0 = left, 1 = right], deg/s
    private String autoStatus = "not run (gp1 START, robot still)";

    @Override
    public void runOpMode() {
        telemetry.setMsTransmissionInterval(100);
        turret = new AryanAxonTurret(hardwareMap); // zeroes at INIT: turret must face the FRONT
        telemetry.addLine("Calibrating Pinpoint - keep the robot STILL");
        telemetry.update();
        Follower follower = Constants.create(hardwareMap);
        BulkReader bulk = new BulkReader(hardwareMap); // LAST: switches the hubs to MANUAL caching
        startGains = gains();

        while (opModeInInit()) {
            bulk.update();
            turret.update();
            follower.update();
            telemetry.addLine("Turret facing the robot FRONT? Robot still?");
            telemetry.addData("Turret", "%+.1f°  %s", turret.angleDeg(), turret.zeroStatus());
            telemetry.update();
        }

        clock.reset();
        while (opModeIsActive()) {
            bulk.update();
            turret.update();
            double t = clock.seconds(), dt = Math.min(t - lastT, 0.1);
            lastT = t;

            double s = gamepad1.right_bumper ? SLOW_SCALE : 1.0;
            double fwd = -gamepad1.left_stick_y, strafe = -gamepad1.left_stick_x;
            double g = driveGain(Math.hypot(fwd, strafe));
            boolean robotStillTest = mode == Mode.STEP || mode == Mode.AUTO;
            if (robotStillTest) follower.manual(0, 0, 0); // STEP / AUTO: robot must not move
            else follower.manual(fwd * g * s, strafe * g * s, turnCurve(-gamepad1.right_stick_x) * s);
            follower.update();
            heading = Math.toDegrees(follower.pose().heading());
            turret.updateHeading(follower.pose().heading());
            angle = turret.angleDeg();

            driverButtons(t);
            tunerButtons();
            if (turret.serviceZero()) { // re-zero in progress: no commands this loop
                showTelemetry();
                continue;
            }

            switch (mode) {
                case LOCK: runLock(); break;
                case STEP: runStep(t); break;
                case AUTO: runAuto(t, dt); break;
                case HOLD:
                default:
                    double manual = gamepad1.left_trigger - gamepad1.right_trigger; // + = left
                    if (Math.abs(manual) > 0.05) {
                        turret.manual(manual);
                        target = angle;
                    } else turret.holdDeg(target);
                    targetRate = 0;
                    break;
            }
            showTelemetry();
        }
        turret.stop();
    }

    // ======================= BUTTONS =======================
    private void driverButtons(double t) {
        if (gamepad1.aWasPressed()) {
            if (mode == Mode.LOCK) toHold(angle);
            else {
                mode = Mode.LOCK;
                lockFieldDeg = wrap180(angle + heading); // keep pointing where it points now
                clearLock();
            }
        }
        if (gamepad1.xWasPressed()) {
            if (mode == Mode.STEP) toHold(angle);
            else {
                mode = Mode.STEP;
                stepPhase = 0;
                clearSteps();
                startStep(t);
            }
        }
        if (gamepad1.yWasPressed()) {
            stepIdx = (stepIdx + 1) % STEP_SIZES.length;
            clearSteps();
        }
        if (gamepad1.bWasPressed()) toHold(0);
        if (gamepad1.backWasPressed()) {
            clearLock();
            clearSteps();
        }
        if (gamepad1.startWasPressed()) {
            mode = Mode.AUTO;
            autoRun = 0;
            autoRunning = false;
            autoPhaseStart = t;
            autoStillFor = 0;
            autoStillRef = Double.NaN;
            autoStatus = "moving to the start spot";
        }
    }

    private void tunerButtons() {
        boolean changed = false;
        if (gamepad2.dpadRightWasPressed()) sel = (sel + 1) % NAMES.length;
        if (gamepad2.dpadLeftWasPressed()) sel = (sel + NAMES.length - 1) % NAMES.length;
        if (gamepad2.rightBumperWasPressed()) pctIdx = Math.min(pctIdx + 1, STEP_PCT.length - 1);
        if (gamepad2.leftBumperWasPressed()) pctIdx = Math.max(pctIdx - 1, 0);
        double f = 1 + STEP_PCT[pctIdx] / 100.0;
        if (gamepad2.dpadUpWasPressed()) { scale(f); changed = true; }
        if (gamepad2.dpadDownWasPressed()) { scale(1 / f); changed = true; }
        if (gamepad2.aWasPressed()) { toggleTerm(); changed = true; }
        if (gamepad2.backWasPressed()) {
            for (int i = 0; i < NAMES.length; i++) set(i, startGains[i]);
            turret.useP = turret.useD = turret.useV = turret.useS = true;
            changed = true;
        }
        if (gamepad2.rightStickButtonWasPressed()) {
            turret.requestZero();
            toHold(0);
        }
        if (changed) { // results always belong to the gains on screen
            clearLock();
            clearSteps();
        }
    }

    private void toHold(double at) {
        mode = Mode.HOLD;
        target = clip(at, LO, HI);
    }

    // ======================= LOCK: hold a field direction while driving =======================
    private void runLock() {
        target = nearestReachable(wrap180(lockFieldDeg - heading));
        // The robot turning counter-clockwise moves the target clockwise (relative to the robot) at the same speed.
        targetRate = -turret.robotOmegaDeg();
        turret.track(target, targetRate);
        double err = target - angle;
        if (Math.abs(targetRate) > TURNING_DPS) turning.add(err, Math.signum(targetRate));
        else still.add(err, 0);
    }

    /** Of desired + k*360, the one inside the travel closest to where the turret is now. */
    private double nearestReachable(double desired) {
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double c = desired + 360.0 * k;
            if (c >= LO && c <= HI && (Double.isNaN(best) || Math.abs(c - angle) < Math.abs(best - angle))) best = c;
        }
        if (!Double.isNaN(best)) return best;
        return Math.abs(angle - LO) < Math.abs(angle - HI) ? LO : HI; // in the small gap at the stops
    }

    private void clearLock() {
        turning.clear();
        still.clear();
    }

    // ======================= STEP =======================
    private void runStep(double t) {
        if (t - stepStart >= STEP_DWELL_SEC) {
            finishStep();
            stepPhase = (stepPhase + 1) % 4;
            startStep(t);
        }
        turret.holdDeg(target);
        targetRate = 0;
        double el = t - stepStart, size = stepTo - stepFrom, err = stepTo - angle;
        if (Math.abs(size) > 0.5) {
            if (Double.isNaN(rise90) && (angle - stepFrom) / size >= 0.9) rise90 = el;
            maxOver = Math.max(maxOver, (angle - stepTo) * Math.signum(size));
        }
        double band = Math.max(AxonTurretController.TOLERANCE_DEG, 0.5);
        int sgn = Math.abs(err) > band ? (int) Math.signum(err) : 0;
        if (sgn != 0) {
            if (lastSign != 0 && sgn != lastSign) rings++;
            lastSign = sgn;
            inBandSince = Double.NaN;
        } else if (Double.isNaN(inBandSince)) inBandSince = el;
        if (el >= STEP_DWELL_SEC - STEADY_SEC) {
            ssSum += Math.abs(err);
            ssN++;
        }
    }

    private void startStep(double t) {
        int[] seq = {1, 0, -1, 0};
        stepFrom = angle;
        stepTo = MID + seq[stepPhase] * STEP_SIZES[stepIdx];
        target = stepTo;
        stepStart = t;
        rise90 = inBandSince = Double.NaN;
        maxOver = ssSum = 0;
        ssN = rings = lastSign = 0;
    }

    private void finishStep() {
        // Not a test step: the first move from wherever it was to the middle, or one cut short by a size change.
        if (Math.abs(Math.abs(stepTo - stepFrom) - STEP_SIZES[stepIdx]) > 0.5 * STEP_SIZES[stepIdx]) return;
        boolean settled = !Double.isNaN(inBandSince) && STEP_DWELL_SEC - inBandSince >= SETTLE_HOLD_SEC;
        double over = Math.max(0, maxOver), steady = ssN == 0 ? 0 : ssSum / ssN;
        stepsN++;
        riseSum += Double.isNaN(rise90) ? STEP_DWELL_SEC : rise90;
        overSum += over;
        steadySum += steady;
        if (settled) {
            settledN++;
            settleSum += inBandSince;
        }
        lastStep = String.format(Locale.US, "%+.0f°: rise %s  over %.1f°  settle %s  rings %d  steady %.2f°",
                stepTo - stepFrom, Double.isNaN(rise90) ? "--" : String.format(Locale.US, "%.2fs", rise90), over,
                settled ? String.format(Locale.US, "%.2fs", inBandSince) : "NO", rings, steady);
    }

    private void clearSteps() {
        stepsN = settledN = 0;
        riseSum = overSum = settleSum = steadySum = 0;
        lastStep = "-";
    }

    // ======================= AUTO: fit power = KS + KV * speed, each way =======================
    private void runAuto(double t, double dt) {
        int p = autoRun / 2;
        int dir = autoRun % 2 == 0 ? 1 : -1;       // + = left (counter-clockwise)
        double start = MID - dir * RUN_UP;
        double winIn = MID - dir * WINDOW_HALF, winOut = MID + dir * WINDOW_HALF;
        targetRate = 0;

        if (!autoRunning) { // go to the start spot and wait until still
            target = start;
            turret.holdDeg(start);
            // Still = the angle stays within 0.75 deg (the speed reading is too noisy to tell "stopped").
            boolean steady = !Double.isNaN(autoStillRef) && Math.abs(angle - autoStillRef) <= 0.75;
            if (!steady) autoStillRef = angle;
            autoStillFor = steady && Math.abs(start - angle) < 3 ? autoStillFor + dt : 0;
            if (autoStillFor >= 0.3 || t - autoPhaseStart > AUTO_GOTO_TIMEOUT) {
                autoRunning = true;
                autoPhaseStart = t;
                prevA = angle;
                prevT = t;
                tIn = Double.NaN;
                autoStatus = String.format(Locale.US, "run %d/4: power %.2f %s", autoRun + 1, AUTO_POWERS[p],
                        dir > 0 ? "LEFT" : "RIGHT");
            }
            return;
        }

        turret.rawPower(dir * AUTO_POWERS[p]);
        double moved = (angle - start) * dir;
        if (t - autoPhaseStart > 0.6 && moved < -5) {
            autoFail("SERVO DIRECTION BACKWARDS (+ power turned it the wrong way): flip AryanAxonTurret.SERVO_REVERSED");
            return;
        }
        if (t - autoPhaseStart > AUTO_RUN_TIMEOUT) {
            autoFail(String.format(Locale.US, "power %.2f %s did not cross the window in %.1f s - too weak? (KS > %.2f)",
                    AUTO_POWERS[p], dir > 0 ? "left" : "right", AUTO_RUN_TIMEOUT, AUTO_POWERS[p]));
            return;
        }
        // Crossing times, interpolated between loops
        if (Double.isNaN(tIn) && (angle - winIn) * dir >= 0) tIn = cross(winIn, t);
        if (!Double.isNaN(tIn) && (angle - winOut) * dir >= 0) {
            double tOut = cross(winOut, t);
            autoSpeed[p][dir > 0 ? 0 : 1] = 2 * WINDOW_HALF / Math.max(1e-3, tOut - tIn);
            turret.rawPower(0);
            autoRun++;
            autoRunning = false;
            autoPhaseStart = t;
            autoStillFor = 0;
            autoStillRef = Double.NaN;
            if (autoRun == 4) finishAuto();
            return;
        }
        prevA = angle;
        prevT = t;
    }

    private double cross(double threshold, double t) {
        double span = angle - prevA;
        double frac = Math.abs(span) < 1e-6 ? 1 : (threshold - prevA) / span;
        return prevT + clip(frac, 0, 1) * (t - prevT);
    }

    private void finishAuto() {
        double[] kv = new double[2], ks = new double[2];
        for (int d = 0; d < 2; d++) {
            double s1 = autoSpeed[0][d], s2 = autoSpeed[1][d];
            if (s2 <= s1 + 1) {
                autoFail(String.format(Locale.US, "speeds did not rise with power (%s: %.0f, %.0f deg/s)",
                        d == 0 ? "left" : "right", s1, s2));
                return;
            }
            kv[d] = (AUTO_POWERS[1] - AUTO_POWERS[0]) / (s2 - s1);
            ks[d] = Math.max(0, AUTO_POWERS[0] - kv[d] * s1);
        }
        AxonTurretController.KV = (kv[0] + kv[1]) / 2;
        AxonTurretController.KS_LEFT = Math.min(ks[0], 0.3);
        AxonTurretController.KS_RIGHT = Math.min(ks[1], 0.3);
        autoStatus = String.format(Locale.US,
                "APPLIED  KV %.5f (L %.5f R %.5f)  KS_LEFT %.3f  KS_RIGHT %.3f | speeds L %.0f/%.0f  R %.0f/%.0f deg/s",
                AxonTurretController.KV, kv[0], kv[1], AxonTurretController.KS_LEFT, AxonTurretController.KS_RIGHT,
                autoSpeed[0][0], autoSpeed[1][0], autoSpeed[0][1], autoSpeed[1][1]);
        clearLock();
        clearSteps();
        toHold(MID);
    }

    private void autoFail(String why) {
        turret.rawPower(0);
        autoStatus = "FAILED: " + why + " (nothing changed)";
        toHold(angle);
    }

    // ======================= GAINS =======================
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

    private static void set(int i, double v) {
        switch (i) {
            case 0: AxonTurretController.KP = v; break;
            case 1: AxonTurretController.KD = v; break;
            case 2: AxonTurretController.KV = v; break;
            case 3: AxonTurretController.KS_LEFT = Math.min(v, 0.4); break;
            case 4: AxonTurretController.KS_RIGHT = Math.min(v, 0.4); break;
            case 5: AxonTurretController.TOLERANCE_DEG = v; break;
            case 6: AxonTurretController.MAX_POWER = Math.min(v, 1.0); break;
            default: AxonTurretController.SLEW_PER_SEC = v; break;
        }
    }

    private static double[] gains() {
        double[] g = new double[NAMES.length];
        for (int i = 0; i < g.length; i++) g[i] = get(i);
        return g;
    }

    private void scale(double f) {
        double v = get(sel);
        set(sel, (v <= 0 && f > 1) ? SEEDS[sel] : v * f);
    }

    private void toggleTerm() {
        switch (sel) {
            case 0: turret.useP = !turret.useP; break;
            case 1: turret.useD = !turret.useD; break;
            case 2: turret.useV = !turret.useV; break;
            case 3: case 4: turret.useS = !turret.useS; break;
            default: break; // limits, not terms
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

    // ======================= TELEMETRY =======================
    private void showTelemetry() {
        String modeText;
        switch (mode) {
            case LOCK: modeText = String.format(Locale.US, "LOCK field %+.0f° - drive and spin", lockFieldDeg); break;
            case STEP: modeText = String.format(Locale.US, "STEP %.0f° around %.0f° - robot still", STEP_SIZES[stepIdx], MID); break;
            case AUTO: modeText = "AUTO - robot still"; break;
            default: modeText = "HOLD (triggers turn it)"; break;
        }
        telemetry.addData("Mode", modeText);
        telemetry.addData("Turret", "%+.1f° -> %+.1f°  err %+.2f°  %+.0f°/s  power %+.2f  robot %+.0f°/s  %.3f V  glitches %d",
                angle, target, target - angle, turret.velDeg(), turret.power(), turret.robotOmegaDeg(), turret.volts(),
                turret.glitchCount());

        telemetry.addLine("--- RESULTS (reset on every gain change) ---");
        telemetry.addData("LOCK turning", turning.text(true));
        telemetry.addData("LOCK still", still.text(false));
        telemetry.addData("STEP avg", stepsN == 0 ? "-" : String.format(Locale.US,
                "%d steps: rise %.2fs  over %.1f°  settled %d/%d (%s)  steady %.2f°", stepsN, riseSum / stepsN,
                overSum / stepsN, settledN, stepsN,
                settledN == 0 ? "--" : String.format(Locale.US, "%.2fs", settleSum / settledN), steadySum / stepsN));
        telemetry.addData("STEP last", lastStep);
        telemetry.addData("AUTO", autoStatus);
        telemetry.addData("HINT", hint());

        telemetry.addLine(String.format(Locale.US, "--- GAINS (gp2: dpad select/change %.0f%%, bumpers step, A term, BACK undo) ---",
                STEP_PCT[pctIdx]));
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addLine(String.format(Locale.US, "%s %-9s " + FORMATS[i] + "%s", i == sel ? ">" : " ", NAMES[i],
                    get(i), termOn(i) ? "" : "  OFF"));
        }
        telemetry.addLine("PASTE: " + String.format(Locale.US,
                "KP = %.5f; KD = %.5f; KV = %.5f; KS_LEFT = %.4f; KS_RIGHT = %.4f; TOLERANCE_DEG = %.2f; MAX_POWER = %.2f; SLEW_PER_SEC = %.2f;",
                AxonTurretController.KP, AxonTurretController.KD, AxonTurretController.KV, AxonTurretController.KS_LEFT,
                AxonTurretController.KS_RIGHT, AxonTurretController.TOLERANCE_DEG, AxonTurretController.MAX_POWER,
                AxonTurretController.SLEW_PER_SEC));
        telemetry.addData("Zero", turret.zeroStatus());
        telemetry.update();
    }

    /** The next thing to change, from the results so far (worst problem first). */
    private String hint() {
        if (autoStatus.startsWith("not run")) return "run AUTO first (gp1 START) - it sets KS and KV";
        if (stepsN >= 4) {
            double over = overSum / stepsN, steady = steadySum / stepsN;
            if (settledN < stepsN / 2 && rings > 2) return "STEP rings: lower KP or raise KD";
            if (over > Math.max(1.0, 0.1 * STEP_SIZES[stepIdx])) return "STEP overshoots: raise KD (or lower KP)";
            if (steady > AxonTurretController.TOLERANCE_DEG + 0.5) return "STEP stops short: raise KP (or KS)";
            if (riseSum / stepsN > 0.6 * STEP_DWELL_SEC) return "STEP slow: raise KP, MAX_POWER or SLEW";
        }
        if (turning.n > 50) {
            double lag = turning.lag();
            if (lag > 0.5) return String.format(Locale.US, "LOCK lags %.1f° while turning: raise KV", lag);
            if (lag < -0.5) return String.format(Locale.US, "LOCK leads %.1f° while turning: lower KV", -lag);
        }
        if (still.n > 50 && still.rms() > AxonTurretController.TOLERANCE_DEG + 0.5) {
            return "LOCK off target when still: raise KP / KS, or lower TOLERANCE";
        }
        if (stepsN < 4 && turning.n <= 50) return "run STEP (gp1 X) or LOCK (gp1 A) and drive";
        return "looks good - try a bigger step size (gp1 Y) or faster spins";
    }

    /** Running error stats: RMS, max and lag (error in the direction the target moves). */
    private static class Acc {
        int n;
        double sumSq, max, lagSum;

        void add(double err, double dir) {
            n++;
            sumSq += err * err;
            max = Math.max(max, Math.abs(err));
            lagSum += err * dir;
        }

        void clear() {
            n = 0;
            sumSq = max = lagSum = 0;
        }

        double rms() {
            return n == 0 ? 0 : Math.sqrt(sumSq / n);
        }

        double lag() {
            return n == 0 ? 0 : lagSum / n;
        }

        String text(boolean withLag) {
            if (n == 0) return "-";
            return String.format(Locale.US, "RMS %.2f°  max %.1f°%s  (%d loops)", rms(), max,
                    withLag ? String.format(Locale.US, "  lag %+.2f°", lag()) : "", n);
        }
    }

    // ======================= HELPERS =======================
    private static double wrap180(double deg) {
        deg %= 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg <= -180.0) deg += 360.0;
        return deg;
    }

    private static double clip(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private static double turnCurve(double stick) {
        double a = Math.abs(stick);
        if (a < TURN_DEADBAND) return 0;
        double t = Math.min(1.0, (a - TURN_DEADBAND) / (1.0 - TURN_DEADBAND));
        return Math.signum(stick) * TURN_MAX * Math.pow(t, TURN_POWER);
    }

    private static double driveGain(double stickMag) {
        double m = Math.min(1.0, stickMag);
        if (m < DRIVE_DEADBAND) return 0;
        double t = (m - DRIVE_DEADBAND) / (1.0 - DRIVE_DEADBAND);
        return (DRIVE_EXPO * t * t * t + (1.0 - DRIVE_EXPO) * t) / m;
    }
}
