package org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.biobuzz.util.BulkReader;

import java.util.ArrayDeque;
import java.util.Locale;

/**
 * TURRET FIX - PIDF TUNER: tune TurretFixPidf's KP / KI / KD / KF / KS / MAX_POWER / TOLERANCE_TICKS live, one at a
 * time, robot standing still. Telemetry prints a line ("PASTE") to copy straight over TurretFixPidf's COEFFICIENTS.
 * Everything is in ENCODER TICKS (400 ticks = one turret turn). + = counter-clockwise (left), - = clockwise (right).
 *
 * BOUNDARIES: every target is clipped to the aim limits (-294 .. +128 ticks) and every power goes through
 * TurretFixPidf.respectBoundaries (slows within 30 ticks of a hard stop, zero at -300 / +133 ticks).
 *
 * BEFORE INIT: turret pointing straight out the robot FRONT (= 0 ticks). Robot still; only the turret moves.
 *
 * gamepad1
 *   TESTS
 *     START  - KS finder: power creeps up each way until the turret moves 2 ticks -> suggested KS
 *     A      - STEP test on/off: target 0 -> +size -> 0 -> -size ... every 2.5 s (KP, KD, KI)
 *     X      - TRACK test on/off: target sweeps back and forth at a steady speed (KF)
 *     Y      - step size (5, 15, 45, 100 ticks) or, in TRACK, sweep speed (50, 100, 200 ticks/s)
 *     B      - stop the test, hold 0         left stick X (while holding) - nudge by hand (boundaries apply)
 *     BACK   - clear the results
 *   COEFFICIENTS
 *     dpad left / right - select     dpad up / down - change by the factor     right bumper - factor (1/5/10/25 %)
 *     left bumper       - selected TERM on/off (tune P alone, then add D, ...)
 *
 * ORDER: (1) START, apply the suggestion (it sets KS). (2) S only + P: 5 and 15 tick steps, raise KP until it gets
 * there fast; ringing -> back off. (3) add D on 45 / 100 tick steps until no overshoot. (4) if it stops a few ticks
 * short, a little KI. (5) TRACK test: raise KF until "lag" is ~0 while it sweeps. (6) copy PASTE into TurretFixPidf.
 */
@TeleOp(name = "Turret Fix - PIDF Tuner", group = "Turret Fix")
public class TurretFixPidfTuner extends LinearOpMode {

    private static final double[] STEP_SIZES = {5, 15, 45, 100};
    private static final double[] TRACK_RATES = {50, 100, 200};
    private static final double STEP_DWELL_SEC = 2.5;
    private static final double SETTLE_HOLD_SEC = 0.25;
    private static final double STEADY_WINDOW_SEC = 0.5;
    private static final double TRACK_LOW = -150, TRACK_HIGH = 100; // ticks, well inside the limits
    private static final double[] FACTORS = {0.01, 0.05, 0.10, 0.25};
    private static final String[] NAMES = {"KP", "KI", "KD", "KF", "KS", "MAX_POWER", "TOLERANCE_TICKS"};
    private static final double[] SEEDS = {0.005, 0.0005, 0.0002, 0.001, 0.02, 0.2, 1};
    private static final double NUDGE_POWER = 0.2;
    // KS finder
    private static final double KS_RAMP_PER_SEC = 0.03, KS_MAX = 0.5;
    private static final int KS_MOVE_TICKS = 2;

    private enum Mode { HOLD, STEP, TRACK, KS_FIND }

    private DcMotorEx motor;
    private final TurretFixPidf pid = new TurretFixPidf();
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
    private int ksDir = 0, ksStart = 0;
    private double ksPower = 0, ksPos = Double.NaN, ksNeg = Double.NaN;
    private String ksStatus = "not run (START)";

    @Override
    public void runOpMode() {
        motor = hardwareMap.get(DcMotorEx.class, TurretConstants.TURRET_MOTOR_NAME);
        motor.setDirection(TurretConstants.TURRET_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); // 0 = where it is now (FRONT)
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);    // our controller only
        motor.setPower(0);
        BulkReader bulk = new BulkReader(hardwareMap);
        ElapsedTime clock = new ElapsedTime();

        while (opModeInInit()) {
            bulk.update();
            telemetry.addLine("Turret pointing out the robot FRONT (= 0 ticks)? Robot still?");
            telemetry.addData("Turret", "%d ticks", motor.getCurrentPosition());
            telemetry.update();
        }

        clock.reset();
        double lastT = 0;
        while (opModeIsActive()) {
            bulk.update();
            double t = clock.seconds();
            double dt = Math.min(t - lastT, 0.1);
            lastT = t;
            int now = motor.getCurrentPosition();
            double vel = motor.getVelocity();

            buttons(t, now);

            double power;
            switch (mode) {
                case KS_FIND:
                    power = ksFinder(dt, now);
                    break;
                case STEP:
                    if (t - stepStart >= STEP_DWELL_SEC) {
                        finishStep();
                        stepPhase = (stepPhase + 1) % 4;
                        startStep(t, now);
                    }
                    power = pid.update(target, now, vel);
                    measureStep(t, now);
                    break;
                case TRACK:
                    double rate = TRACK_RATES[rateIdx];
                    target += trackDir * rate * dt;
                    if (target >= TRACK_HIGH) { target = TRACK_HIGH; trackDir = -1; }
                    if (target <= TRACK_LOW) { target = TRACK_LOW; trackDir = 1; }
                    target = TurretFixPidf.clipTarget(target);
                    power = pid.update(target, now, vel);
                    if (Math.abs(pid.targetRateTps()) > 0.8 * rate) { // only while sweeping, not at the turnarounds
                        double err = target - now;
                        lagSum += err * Math.signum(trackDir);
                        absSum += Math.abs(err);
                        trackN++;
                    }
                    break;
                case HOLD:
                default:
                    double stick = -gamepad1.left_stick_x;
                    if (Math.abs(stick) > 0.1) {
                        power = pid.respectBoundaries(stick * NUDGE_POWER, now);
                        target = TurretFixPidf.clipTarget(now); // hold where you leave it
                        pid.reset();
                    } else {
                        power = pid.update(target, now, vel);
                    }
                    break;
            }
            motor.setPower(power);
            telemetry(now, vel);
        }
        motor.setPower(0);
    }

    // ======================= BUTTONS =======================
    private void buttons(double t, int now) {
        if (gamepad1.aWasPressed()) {
            if (mode == Mode.STEP) toHold(0);
            else {
                mode = Mode.STEP;
                stepPhase = 0;
                pid.reset();
                startStep(t, now);
            }
        }
        if (gamepad1.xWasPressed()) {
            if (mode == Mode.TRACK) toHold(0);
            else {
                mode = Mode.TRACK;
                target = TurretFixPidf.clipTarget(now);
                trackDir = 1;
                lagSum = absSum = 0;
                trackN = 0;
                pid.reset();
            }
        }
        if (gamepad1.yWasPressed()) {
            if (mode == Mode.TRACK) {
                rateIdx = (rateIdx + 1) % TRACK_RATES.length;
                lagSum = absSum = 0;
                trackN = 0;
            } else stepIdx = (stepIdx + 1) % STEP_SIZES.length;
        }
        if (gamepad1.bWasPressed()) toHold(0);
        if (gamepad1.backWasPressed()) results.clear();
        if (gamepad1.startWasPressed()) {
            mode = Mode.KS_FIND;
            ksPos = ksNeg = Double.NaN;
            ksDir = now > 0 ? -1 : 1; // toward the middle of the travel first
            ksPower = 0;
            ksStart = now;
            ksStatus = "ramping " + (ksDir > 0 ? "+" : "-");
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
        target = TurretFixPidf.clipTarget(at);
        pid.reset();
    }

    private double get(int i) {
        switch (i) {
            case 0: return TurretFixPidf.KP;
            case 1: return TurretFixPidf.KI;
            case 2: return TurretFixPidf.KD;
            case 3: return TurretFixPidf.KF;
            case 4: return TurretFixPidf.KS;
            case 5: return TurretFixPidf.MAX_POWER;
            default: return TurretFixPidf.TOLERANCE_TICKS;
        }
    }

    private void scale(double f) {
        double v = get(sel);
        v = (v <= 0 && f > 1) ? SEEDS[sel] : v * f;
        if (sel == 6) v = Math.max(0, Math.round(v * 2) / 2.0); // tolerance in half ticks
        switch (sel) {
            case 0: TurretFixPidf.KP = v; break;
            case 1: TurretFixPidf.KI = v; break;
            case 2: TurretFixPidf.KD = v; break;
            case 3: TurretFixPidf.KF = v; break;
            case 4: TurretFixPidf.KS = Math.min(v, 0.5); break;
            case 5: TurretFixPidf.MAX_POWER = Math.min(v, 1.0); break;
            default: TurretFixPidf.TOLERANCE_TICKS = v; break;
        }
    }

    private void toggleTerm() {
        switch (sel) {
            case 0: pid.useP = !pid.useP; break;
            case 1: pid.useI = !pid.useI; break;
            case 2: pid.useD = !pid.useD; break;
            case 3: pid.useF = !pid.useF; break;
            case 4: pid.useS = !pid.useS; break;
            default: break; // MAX_POWER / TOLERANCE are limits, not terms
        }
    }

    private boolean termOn(int i) {
        switch (i) {
            case 0: return pid.useP;
            case 1: return pid.useI;
            case 2: return pid.useD;
            case 3: return pid.useF;
            case 4: return pid.useS;
            default: return true;
        }
    }

    // ======================= STEP TEST =======================
    private void startStep(double t, int now) {
        int[] seq = {1, 0, -1, 0};
        stepFrom = now;
        stepTo = TurretFixPidf.clipTarget(seq[stepPhase] * STEP_SIZES[stepIdx]);
        target = stepTo;
        stepStart = t;
        rise90 = inBandSince = Double.NaN;
        maxOver = ssSum = ssMax = 0;
        ssN = crossings = lastSign = 0;
    }

    private void measureStep(double t, int now) {
        double el = t - stepStart, size = stepTo - stepFrom, err = stepTo - now;
        if (Math.abs(size) > 0.5) {
            if (Double.isNaN(rise90) && (now - stepFrom) / size >= 0.9) rise90 = el;
            maxOver = Math.max(maxOver, (now - stepTo) * Math.signum(size));
        }
        double band = Math.max(TurretFixPidf.TOLERANCE_TICKS, 1);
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
        double el = STEP_DWELL_SEC;
        boolean settled = !Double.isNaN(inBandSince) && el - inBandSince >= SETTLE_HOLD_SEC;
        results.addFirst(String.format(Locale.US, "%+4.0f | rise %s | settle %s | over %.1f | rings %d | ss %.1f/%.0f",
                stepTo - stepFrom, Double.isNaN(rise90) ? "--" : String.format(Locale.US, "%.2fs", rise90),
                settled ? String.format(Locale.US, "%.2fs", inBandSince) : "--", Math.max(0, maxOver), crossings,
                ssN == 0 ? 0 : ssSum / ssN, ssMax));
        while (results.size() > 6) results.removeLast();
    }

    // ======================= KS FINDER =======================
    private double ksFinder(double dt, int now) {
        ksPower += KS_RAMP_PER_SEC * dt;
        if (ksPower > KS_MAX) {
            ksStatus = "FAILED: no movement " + (ksDir > 0 ? "+" : "-") + " up to " + KS_MAX;
            toHold(now);
            return 0;
        }
        if (Math.abs(now - ksStart) >= KS_MOVE_TICKS) {
            if (ksDir > 0) ksPos = ksPower;
            else ksNeg = ksPower;
            if (Double.isNaN(ksPos) || Double.isNaN(ksNeg)) {
                ksDir = -ksDir;
                ksPower = 0;
                ksStart = now;
                ksStatus = "ramping " + (ksDir > 0 ? "+" : "-");
                return 0;
            }
            TurretFixPidf.KS = 0.9 * Math.max(ksPos, ksNeg); // just under the harder direction
            ksStatus = String.format(Locale.US, "done: + %.3f  - %.3f -> KS = %.3f (applied)", ksPos, ksNeg, TurretFixPidf.KS);
            toHold(now);
            return 0;
        }
        return pid.respectBoundaries(ksDir * ksPower, now);
    }

    // ======================= TELEMETRY =======================
    private void telemetry(int now, double vel) {
        telemetry.addData("Mode", "%s%s", mode, mode == Mode.STEP ? String.format(Locale.US, " (size %.0f, Y)", STEP_SIZES[stepIdx])
                : mode == Mode.TRACK ? String.format(Locale.US, " (%.0f ticks/s, Y)", TRACK_RATES[rateIdx]) : "");
        telemetry.addData("Turret", "%+d ticks  target %+.1f  error %+.1f  speed %.0f t/s", now, target, target - now, vel);
        telemetry.addData("Terms", pid.terms());
        telemetry.addLine("--- COEFFICIENTS (dpad L/R select, U/D change, RB factor, LB term on/off) ---");
        telemetry.addData("Factor", "%.0f%%", FACTORS[factorIdx] * 100);
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addData((i == sel ? "> " : "   ") + NAMES[i], "%.5f%s", get(i), termOn(i) ? "" : "   (OFF)");
        }
        telemetry.addData("KS finder (START)", ksStatus);
        if (mode == Mode.TRACK || trackN > 0) {
            telemetry.addData("TRACK", trackN == 0 ? "sweeping..." : String.format(Locale.US,
                    "lag %+.1f ticks (raise KF if +), |error| %.1f ticks", lagSum / trackN, absSum / trackN));
        }
        telemetry.addLine("--- STEPS (newest first, BACK clear) ---");
        for (String r : results) telemetry.addLine(r);
        telemetry.addLine("--- PASTE into TurretFixPidf ---");
        telemetry.addLine(TurretFixPidf.pasteLine());
        telemetry.update();
    }
}
