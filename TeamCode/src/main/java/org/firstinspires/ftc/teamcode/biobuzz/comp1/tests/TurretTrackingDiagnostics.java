package org.firstinspires.ftc.teamcode.biobuzz.comp1.tests;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.pedro.Constants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.AxonTurretAimOdo;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.RedHiveGoal;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretController;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.Hive;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.HiveTilt;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.TagObservation;
import org.firstinspires.ftc.teamcode.biobuzz.util.BulkReader;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * RED: finds WHY the turret ends up permanently mis-aimed after driving for a while.
 *
 * It keeps THREE robot poses side by side and never writes vision into the odometry (unless asked):
 *   ODO    - pure Pinpoint odometry from the start spot. Never corrected.
 *   VISION - each Limelight frame on its own: heading from the tags, X/Y from the tags using THAT heading.
 *   FUSED  - an exact software copy of BioBuzzTeleOp's correction (20% X/Y, 5% heading per frame, heading only fixed
 *            while < 15 deg off, X/Y placed using the FUSED heading, frames > 18 in off ignored).
 * and checks the turret mechanism itself against tape marks. Each suspect gets its own test:
 *
 *   ODOMETRY DRIFT    gp1 A at the start spot: ODO error vs. the known spot after driving.
 *   APRILTAG / CAMERA gp1 A at the start spot: VISION error vs. the known spot (is the camera math right?).
 *   FUSION (TeleOp)   live FUSED-vs-VISION vs. ODO-vs-VISION; counts frames whose heading error is past the 15 deg
 *                     gate (the TeleOp never fixes those) and frames past the 18 in jump limit.
 *   setPose WRITES    gp1 X toggles a "write-back" test: on every vision frame it does follower.setPose(same pose),
 *                     like the TeleOp does with its correction. Compare start-spot drift with it on vs. off.
 *   BELT / PULLEY     gp1 dpad up/left/right drive the turret to 0 / +90 / -90; nudge it onto the tape mark with
 *                     gp2 left stick, gp1 Y records how far the encoder is off. Growing offset = slipping.
 *                     Checks alternate the approach side -> the difference is BACKLASH. +90/-90 vs 0 -> scale error.
 *   BELT UNDER LOAD   gp1 B: 6 fast full swings, then a 0 check. Offset jump = belt skips under load.
 *   TURRET CONTROL    live "control error" (turret vs. its own target) vs. "pose error" (aim from the chosen pose
 *                     vs. aim from VISION).
 *
 * Turret limits are TurretController / TurretConstants, the same ones BioBuzzTeleOp uses.
 *
 * BEFORE INIT
 *   1. TAPE MARKS: one on the chassis and one on the turret that line up when the turret points straight FORWARD
 *      (0 deg). Also chassis marks for exactly +90 (turret pointing robot-LEFT) and -90 (robot-RIGHT).
 *   2. Robot on the Auto V4 start spot (29.0, 133.7) facing the audience, turret on its 0 mark. Still during INIT.
 *
 * gamepad1 (driver)
 *   sticks / right bumper - drive (same curves as BioBuzzTeleOp) / slow
 *   A          - START-SPOT CHECK: "the robot is exactly on the start spot right now" (do this every few minutes)
 *   START      - reset ODO and FUSED to the start spot (robot must be on it)
 *   X          - write-back test on / off
 *   dpad up / left / right - TURRET CHECK at 0 / +90 / -90, then gp1 Y when the marks line up
 *   B          - belt stress test (then a 0 check)
 *   BACK       - clear the live averages
 * gamepad2 (operator)
 *   left stick X - fine turret nudge (in a check: line up the marks; otherwise: manual override)
 *   dpad up / left / right / down - turret aims from FUSED / ODO / VISION / holds 0
 *   A          - FUSED := VISION now (like the TeleOp's force update)
 *   Y          - next telemetry page (VERDICT, POSES, TURRET, VISION)
 *
 * Everything is logged to FIRST/turret_diag_<date>.csv on the Control Hub (20 rows/s plus every check).
 */
@TeleOp(name = "Turret Tracking Diagnostics (Red)", group = "BioBuzz Tests")
public class TurretTrackingDiagnostics extends LinearOpMode {

    // ======================= SAME AS BioBuzzTeleOp =======================
    private static final long MAX_STALENESS_MS = 100;
    private static final double MAX_TAG_RANGE_IN = 110.0;
    private static final double XY_GAIN = 0.2;
    private static final double HEADING_GAIN = 0.05;
    private static final double HEADING_GATE_DEG = 15.0;
    private static final double MAX_JUMP_IN = 18.0;
    private static final int RELOCK_AFTER_FRAMES = 15;
    private static final double MAX_TURN_RATE_FOR_VISION_DEG = 120.0;
    private static final double SLOW_MODE_SCALE = 0.4;
    private static final double TURN_POWER = 3.0, TURN_MAX = 0.9, TURN_DEADBAND = 0.05;
    private static final double DRIVE_EXPO = 0.4, DRIVE_DEADBAND = 0.05;
    private static final Pose START = AxonTurretAimOdo.START;

    // ======================= TEST SETTINGS =======================
    private static final double POSE_HISTORY_SEC = 1.0;
    private static final double STATS_WINDOW_SEC = 5.0;
    private static final double VISION_FRESH_SEC = 0.5;
    private static final double FINE_POWER = 0.12;          // gp2 stick nudge, slow enough to line up marks
    private static final double STICK_DEADBAND = 0.1;
    private static final double APPROACH_OFFSET_DEG = 15.0; // checks approach from this far to one side
    private static final double STRESS_DEG = 120.0;         // within the -130..+220 targets either way
    private static final int STRESS_LEGS = 12;               // 6 full swings
    private static final double LEG_TIMEOUT_SEC = 2.5;
    private static final double STILL_SPEED_IN_S = 1.0, STILL_TURN_DEG_S = 2.0, STILL_TIME_SEC = 1.0;
    private static final double LOG_PERIOD_SEC = 0.05;

    // Verdict thresholds
    private static final double BAD_XY_IN = 2.0, BAD_DEG = 2.0;
    private static final double SLIP_DEG = 2.0, BACKLASH_DEG = 1.5, CONTROL_BAD_DEG = 2.0;

    private enum Aim { FUSED, ODO, VISION, HOLD0 }

    private enum TurretMode { AIM, CHECK_APPROACH, CHECK_HOLD, STRESS }

    // ======================= HARDWARE =======================
    private Follower follower;
    private Limelight3A limelight;
    private TurretController turret;
    private final RedHiveGoal goal = new RedHiveGoal(START.y());
    private final ElapsedTime clock = new ElapsedTime();

    // ======================= POSES =======================
    /** {t, x, y, h} of pure odometry, to match a frame with the pose from when it was taken. */
    private final ArrayDeque<double[]> odoHistory = new ArrayDeque<>();
    /** FUSED = R(fTheta) * ODO + (fTx, fTy): a rigid transform on top of odometry (what setPose does in the TeleOp). */
    private double fTheta = 0, fTx = 0, fTy = 0;
    private int outlierFrames = 0;
    /** Latest vision pose {x, y, h} at capture, the ODO pose at that capture, and when. NaN-free once valid. */
    private double[] visionPose = null, visionOdoThen = null;
    private double visionTime = -1;
    private int lastTagCount = 0;
    private double lastMinRange = Double.NaN, lastLatencyMs = Double.NaN;
    private int framesUsed = 0, framesWithHeading = 0, framesBlocked = 0;
    private int headingGateFrames = 0, jumpFrames = 0, teleopWouldRelock = 0;
    private boolean writeBack = false;
    private int writeBacks = 0;
    private double distanceDrivenIn = 0, turnedDeg = 0;

    // ======================= STATS =======================
    private final Rolling odoVsVisionXY = new Rolling(), odoVsVisionH = new Rolling();
    private final Rolling fusedVsVisionXY = new Rolling(), fusedVsVisionH = new Rolling();
    private final Rolling poseAimErr = new Rolling(), controlErr = new Rolling(), totalAimErr = new Rolling();
    private final Welford stillX = new Welford(), stillY = new Welford(), stillH = new Welford();
    private double stillSince = -1, stillHeadingStart = Double.NaN, stillDriftDeg = 0, stillTotalSec = 0;
    private double speedInS = 0, turnDegS = 0;

    // ======================= TURRET CHECKS =======================
    private TurretMode turretMode = TurretMode.AIM;
    private Aim aim = Aim.FUSED;
    private double checkAngle = 0;
    private int approachSide = 1;
    private double modeStart = 0;
    private int stressLeg = 0;
    private double stressPeakVel = 0;
    private final List<double[]> checks = new ArrayList<>();      // {t, angle, side, offsetDeg, afterStress}
    private boolean pendingStressFlag = false;
    private final List<double[]> startChecks = new ArrayList<>(); // {t, odoXY, odoH, fusedXY, fusedH, visXY, visH, driven, writeBack}

    private int page = 0;
    private String lastEvent = "-";
    private BufferedWriter log;
    private double lastLogTime = -1;

    // =====================================================================================================
    @Override
    public void runOpMode() {
        turret = new TurretController(hardwareMap); // zeroes the turret encoder: turret must be on its 0 mark
        telemetry.addLine("Calibrating Pinpoint - keep the robot STILL");
        telemetry.update();
        follower = Constants.create(hardwareMap);
        follower.setPose(START);
        BulkReader bulk = new BulkReader(hardwareMap); // after Constants.create (it sets AUTO caching)

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(HiveTagGeometry.APRILTAG_PIPELINE);
        limelight.start();
        openLog();

        try {
            while (opModeInInit()) {
                bulk.update();
                follower.update();
                Pose p = follower.pose();
                telemetry.addLine("Robot on the start spot facing the audience? Turret on its 0 mark?");
                telemetry.addData("ODO", "(%.1f, %.1f) %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
                telemetry.addData("Turret", "%.1f°", turret.angleDeg());
                telemetry.update();
            }
            clock.reset();
            while (opModeIsActive()) {
                bulk.update();
                loopOnce();
            }
        } finally {
            turret.stop();
            limelight.stop();
            closeLog();
        }
    }

    private void loopOnce() {
        double now = clock.seconds();

        // ---- drive (same feel as BioBuzzTeleOp) ----
        double scale = gamepad1.right_bumper ? SLOW_MODE_SCALE : 1.0;
        double fwd = -gamepad1.left_stick_y, strafe = -gamepad1.left_stick_x;
        double g = driveGain(Math.hypot(fwd, strafe));
        follower.manual(fwd * g * scale, strafe * g * scale, turnCurve(-gamepad1.right_stick_x) * scale);
        follower.update();

        Pose p = follower.pose();
        double[] odo = {p.x(), p.y(), p.heading()};
        trackMotion(now, odo);
        turret.updateHeading(odo[2]); // turn rate is the same for every pose estimate

        handleButtons(now, odo);
        updateVision(now, odo);
        trackStillness(now, odo);

        double[] fused = fusedOf(odo);
        double[] visionNow = visionNow(now, odo);
        double[] chosen = aim == Aim.FUSED ? fused : aim == Aim.ODO ? odo : visionNow;

        goal.update(fused[1]);
        double target = runTurret(now, chosen);
        measureAim(now, chosen, visionNow, target);

        writeLog(now, odo, fused, visionNow, target);
        addTelemetry(now, odo, fused, visionNow, target);
        telemetry.update();
    }

    // ======================= BUTTONS =======================
    private void handleButtons(double now, double[] odo) {
        if (gamepad1.aWasPressed()) startSpotCheck(now, odo);
        if (gamepad1.startWasPressed()) {
            follower.setPose(START);
            fTheta = fTx = fTy = 0; // FUSED = ODO = start spot
            odoHistory.clear();
            visionPose = null;      // its odometry reference was from before the reset
            visionOdoThen = null;
            turret.resetHeadingTracking();
            distanceDrivenIn = turnedDeg = 0;
            event(now, "RESET to start spot");
        }
        if (gamepad1.xWasPressed()) {
            writeBack = !writeBack;
            event(now, "write-back test " + (writeBack ? "ON" : "OFF"));
        }
        if (gamepad1.backWasPressed()) {
            for (Rolling r : new Rolling[]{odoVsVisionXY, odoVsVisionH, fusedVsVisionXY, fusedVsVisionH,
                    poseAimErr, controlErr, totalAimErr}) r.clear();
            headingGateFrames = jumpFrames = teleopWouldRelock = 0;
            event(now, "averages cleared");
        }
        if (gamepad1.dpadUpWasPressed()) startCheck(now, 0);
        if (gamepad1.dpadLeftWasPressed()) startCheck(now, 90);
        if (gamepad1.dpadRightWasPressed()) startCheck(now, -90);
        if (gamepad1.bWasPressed()) {
            turretMode = TurretMode.STRESS;
            stressLeg = 0;
            stressPeakVel = 0;
            modeStart = now;
            event(now, "belt stress test started");
        }
        if (gamepad1.yWasPressed() && turretMode == TurretMode.CHECK_HOLD) recordCheck(now);

        Aim before = aim;
        if (gamepad2.dpadUpWasPressed()) aim = Aim.FUSED;
        if (gamepad2.dpadLeftWasPressed()) aim = Aim.ODO;
        if (gamepad2.dpadRightWasPressed()) aim = Aim.VISION;
        if (gamepad2.dpadDownWasPressed()) aim = Aim.HOLD0;
        if (aim != before) {
            turret.resetHeadingTracking(); // the aim pose jumps: don't read it as robot motion
            event(now, "aim source " + aim);
        }
        if (gamepad2.aWasPressed()) {
            double[] v = visionNow(now, odo);
            if (v != null) {
                setFusedTo(v, odo);
                turret.resetHeadingTracking();
                event(now, "FUSED := VISION");
            }
        }
        if (gamepad2.yWasPressed()) page = (page + 1) % 4;
    }

    // ======================= VISION (+ the TeleOp's correction, replicated) =======================
    private void updateVision(double now, double[] odo) {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_STALENESS_MS) return;
        if (Math.abs(turret.robotOmegaDeg()) > MAX_TURN_RATE_FOR_VISION_DEG) {
            framesBlocked++;
            return;
        }
        List<TagObservation> tags = HiveTagGeometry.readTags(result);
        tags.removeIf(t -> t.rangeIn > MAX_TAG_RANGE_IN);
        lastTagCount = tags.size();
        if (tags.isEmpty()) return;
        HiveTilt red = HiveTagGeometry.measureHive(tags, Hive.RED);
        HiveTilt blue = HiveTagGeometry.measureHive(tags, Hive.BLUE);
        lastMinRange = Double.MAX_VALUE;
        for (TagObservation t : tags) lastMinRange = Math.min(lastMinRange, t.rangeIn);

        double ageSec = (result.getCaptureLatency() + result.getTargetingLatency() + result.getStaleness()) / 1000.0;
        lastLatencyMs = ageSec * 1000.0;
        double[] odoThen = odoAt(now - ageSec);
        double[] fusedThen = fusedOf(odoThen);
        double visionHeading = HiveTagGeometry.headingFromTagPair(tags);
        framesUsed++;

        // ---- VISION on its own (only with a tag heading: otherwise X/Y would borrow another estimate's heading) ----
        if (!Double.isNaN(visionHeading)) {
            framesWithHeading++;
            double[] xy = estimateXY(tags, red, blue, visionHeading);
            if (xy != null) {
                double[] before = visionNow(now, odo);
                visionPose = new double[]{xy[0], xy[1], visionHeading};
                visionOdoThen = odoThen;
                visionTime = now - ageSec;
                double[] after = visionNow(now, odo);
                if (aim == Aim.VISION && before != null && after != null) { // a new frame is a jump, not motion
                    turret.notePoseShift(after[0] - before[0], after[1] - before[1],
                            HiveTagGeometry.normalizeAngle(after[2] - before[2]));
                }
                odoVsVisionXY.add(now, Math.hypot(odoThen[0] - xy[0], odoThen[1] - xy[1]));
                odoVsVisionH.add(now, Math.abs(degDiff(odoThen[2], visionHeading)));
                fusedVsVisionXY.add(now, Math.hypot(fusedThen[0] - xy[0], fusedThen[1] - xy[1]));
                fusedVsVisionH.add(now, Math.abs(degDiff(fusedThen[2], visionHeading)));
            }
        }

        // ---- FUSED: exactly BioBuzzTeleOp.correct() ----
        double[] xyF = estimateXY(tags, red, blue, fusedThen[2]); // TeleOp places X/Y with ITS OWN heading
        if (xyF != null) {
            double errX = xyF[0] - fusedThen[0], errY = xyF[1] - fusedThen[1];
            if (Math.hypot(errX, errY) > MAX_JUMP_IN) {
                jumpFrames++;
                if (++outlierFrames >= RELOCK_AFTER_FRAMES) {
                    teleopWouldRelock++;
                    outlierFrames = 0;
                    event(now, "TeleOp would RE-LOCALIZE here (15 frames > 18 in off)");
                }
            } else {
                outlierFrames = 0;
                double dh = 0;
                if (!Double.isNaN(visionHeading)) {
                    double errH = HiveTagGeometry.normalizeAngle(visionHeading - fusedThen[2]);
                    if (Math.abs(errH) < Math.toRadians(HEADING_GATE_DEG)) dh = HEADING_GAIN * errH;
                    else headingGateFrames++; // the TeleOp NEVER corrects this heading
                }
                shiftFused(XY_GAIN * errX, XY_GAIN * errY, dh, odo);
            }
        }

        // ---- write-back test: the same Pinpoint write the TeleOp makes on every frame, but moving nothing ----
        if (writeBack) {
            follower.setPose(follower.pose());
            writeBacks++;
        }
    }

    /** Latest vision pose carried forward to NOW with the odometry motion since its capture; null if stale. */
    private double[] visionNow(double now, double[] odo) {
        if (visionPose == null || now - visionTime > VISION_FRESH_SEC) return null;
        double dxw = odo[0] - visionOdoThen[0], dyw = odo[1] - visionOdoThen[1];
        double c0 = Math.cos(-visionOdoThen[2]), s0 = Math.sin(-visionOdoThen[2]);
        double fwd = c0 * dxw - s0 * dyw, left = s0 * dxw + c0 * dyw; // motion in the robot frame at capture
        double c = Math.cos(visionPose[2]), s = Math.sin(visionPose[2]);
        return new double[]{visionPose[0] + c * fwd - s * left, visionPose[1] + s * fwd + c * left,
                HiveTagGeometry.normalizeAngle(visionPose[2] + odo[2] - visionOdoThen[2])};
    }

    // ======================= FUSED transform =======================
    private double[] fusedOf(double[] o) {
        double c = Math.cos(fTheta), s = Math.sin(fTheta);
        return new double[]{c * o[0] - s * o[1] + fTx, s * o[0] + c * o[1] + fTy,
                HiveTagGeometry.normalizeAngle(o[2] + fTheta)};
    }

    /** Same as the TeleOp's setPose(current + d): later motion is integrated with the corrected heading. */
    private void shiftFused(double dx, double dy, double dh, double[] odoNow) {
        double[] f = fusedOf(odoNow);
        setFusedTo(new double[]{f[0] + dx, f[1] + dy, f[2] + dh}, odoNow);
        // Same as the TeleOp: a correction is not the robot moving (keeps the turret's velocity feedforward clean)
        if (aim == Aim.FUSED) turret.notePoseShift(dx, dy, dh);
    }

    private void setFusedTo(double[] pose, double[] odoNow) {
        fTheta = HiveTagGeometry.normalizeAngle(pose[2] - odoNow[2]);
        double c = Math.cos(fTheta), s = Math.sin(fTheta);
        fTx = pose[0] - (c * odoNow[0] - s * odoNow[1]);
        fTy = pose[1] - (s * odoNow[0] + c * odoNow[1]);
    }

    // ======================= ODOMETRY BOOKKEEPING =======================
    private void trackMotion(double now, double[] odo) {
        double[] last = odoHistory.peekLast();
        if (last != null) {
            double dt = now - last[0];
            double ds = Math.hypot(odo[0] - last[1], odo[1] - last[2]);
            double dhDeg = Math.abs(degDiff(odo[2], last[3]));
            distanceDrivenIn += ds;
            turnedDeg += dhDeg;
            if (dt > 1e-3) {
                speedInS += 0.3 * (ds / dt - speedInS);
                turnDegS += 0.3 * (dhDeg / dt - turnDegS);
            }
        }
        odoHistory.addLast(new double[]{now, odo[0], odo[1], odo[2]});
        while (now - odoHistory.peekFirst()[0] > POSE_HISTORY_SEC) odoHistory.removeFirst();
    }

    private double[] odoAt(double time) {
        double[] best = odoHistory.peekLast();
        for (double[] q : odoHistory) if (Math.abs(q[0] - time) < Math.abs(best[0] - time)) best = q;
        return new double[]{best[1], best[2], best[3]};
    }

    /** Standing still: IMU heading drift rate and vision jitter (camera noise with nothing moving). */
    private void trackStillness(double now, double[] odo) {
        boolean still = speedInS < STILL_SPEED_IN_S && turnDegS < STILL_TURN_DEG_S;
        if (!still) {
            if (stillSince >= 0 && !Double.isNaN(stillHeadingStart) && now - stillSince > STILL_TIME_SEC) {
                stillDriftDeg += Math.abs(degDiff(odo[2], stillHeadingStart));
                stillTotalSec += now - stillSince;
            }
            stillSince = -1;
            stillHeadingStart = Double.NaN;
            stillX.clear();
            stillY.clear();
            stillH.clear();
            return;
        }
        if (stillSince < 0) {
            stillSince = now;
            stillHeadingStart = odo[2];
        }
        if (now - stillSince > STILL_TIME_SEC && visionPose != null && now - visionTime < 0.1) {
            stillX.add(visionPose[0]);
            stillY.add(visionPose[1]);
            stillH.add(Math.toDegrees(visionPose[2]));
        }
    }

    // ======================= START-SPOT CHECK =======================
    private void startSpotCheck(double now, double[] odo) {
        double[] f = fusedOf(odo);
        double[] v = visionNow(now, odo);
        double[] row = {now,
                Math.hypot(odo[0] - START.x(), odo[1] - START.y()), degDiff(odo[2], START.heading()),
                Math.hypot(f[0] - START.x(), f[1] - START.y()), degDiff(f[2], START.heading()),
                v == null ? Double.NaN : Math.hypot(v[0] - START.x(), v[1] - START.y()),
                v == null ? Double.NaN : degDiff(v[2], START.heading()),
                distanceDrivenIn, writeBack ? 1 : 0};
        startChecks.add(row);
        event(now, String.format(Locale.US, "START CHECK odo %.1fin %.1f° | fused %.1fin %.1f° | vision %s | driven %.0fin%s",
                row[1], row[2], row[3], row[4], v == null ? "no tags" : String.format(Locale.US, "%.1fin %.1f°", row[5], row[6]),
                distanceDrivenIn, writeBack ? " | WRITE-BACK ON" : ""));
    }

    // ======================= TURRET =======================
    private void startCheck(double now, double angle) {
        checkAngle = angle;
        approachSide = -approachSide; // alternate sides -> backlash shows up as a difference
        turretMode = TurretMode.CHECK_APPROACH;
        modeStart = now;
        turret.resetHeadingTracking();
        event(now, String.format(Locale.US, "turret check at %+.0f° (approach from the %s)", angle, approachSide > 0 ? "+ side" : "- side"));
    }

    private void recordCheck(double now) {
        double offset = turret.angleDeg() - checkAngle; // encoder reading when PHYSICALLY on the mark
        checks.add(new double[]{now, checkAngle, approachSide, offset, pendingStressFlag ? 1 : 0});
        pendingStressFlag = false;
        turretMode = TurretMode.AIM;
        turret.resetHeadingTracking();
        event(now, String.format(Locale.US, "TURRET CHECK %+.0f°: encoder off by %+.2f° (%+.1f ticks), approach %s",
                checkAngle, offset, offset / 360.0 * TurretConstants.TICKS_PER_TURRET_REV, approachSide > 0 ? "+" : "-"));
    }

    /** Runs whichever turret mode is active. Returns the turret target (continuous degrees), NaN if none. */
    private double runTurret(double now, double[] chosen) {
        double nudge = -gamepad2.left_stick_x; // left = counter-clockwise (+)
        boolean nudging = Math.abs(nudge) > STICK_DEADBAND;
        switch (turretMode) {
            case CHECK_APPROACH: {
                double pre = clipTarget(checkAngle + approachSide * APPROACH_OFFSET_DEG);
                turret.driveTo(pre);
                if (Math.abs(turret.angleDeg() - pre) < 2.0 || now - modeStart > LEG_TIMEOUT_SEC) {
                    turretMode = TurretMode.CHECK_HOLD;
                    modeStart = now;
                }
                return pre;
            }
            case CHECK_HOLD:
                // Drive to the check angle; once the operator nudges, just brake where they leave it.
                if (nudging) {
                    turret.openLoop(nudge * FINE_POWER);
                    modeStart = -1; // operator has taken over
                } else if (modeStart < 0) {
                    turret.stop();
                } else {
                    turret.driveTo(checkAngle);
                }
                return checkAngle;
            case STRESS: {
                double legTarget = clipTarget(stressLeg % 2 == 0 ? STRESS_DEG : -STRESS_DEG);
                turret.driveTo(legTarget);
                stressPeakVel = Math.max(stressPeakVel, Math.abs(turret.velocityDeg()));
                if (Math.abs(turret.angleDeg() - legTarget) < 3.0 || now - modeStart > LEG_TIMEOUT_SEC) {
                    stressLeg++;
                    modeStart = now;
                    if (stressLeg >= STRESS_LEGS) {
                        event(now, String.format(Locale.US, "stress done, peak %.0f°/s -> now check 0", stressPeakVel));
                        pendingStressFlag = true;
                        startCheck(now, 0);
                    }
                }
                return legTarget;
            }
            case AIM:
            default:
                if (nudging) {
                    turret.manual(nudge);
                    return Double.NaN;
                }
                if (aim == Aim.HOLD0) {
                    turret.driveTo(0);
                    return 0;
                }
                if (chosen == null) {
                    turret.stop(); // VISION selected but no fresh frame
                    return Double.NaN;
                }
                return turret.aimAt(chosen[0], chosen[1], chosen[2], goal.x(), goal.y());
        }
    }

    private static double clipTarget(double deg) {
        return Math.max(TurretConstants.MIN_DEG, Math.min(TurretConstants.MAX_DEG, deg));
    }

    /** Splits the aim error: pose error (chosen pose vs. VISION) + control error (turret vs. its target). */
    private void measureAim(double now, double[] chosen, double[] visionNow, double target) {
        if (turretMode != TurretMode.AIM || Double.isNaN(target) || aim == Aim.HOLD0) return;
        double angle = turret.angleDeg();
        controlErr.add(now, Math.abs(target - angle));
        if (visionNow == null || chosen == null) return;
        double visAim = TurretController.desiredDeg(visionNow[0], visionNow[1], visionNow[2], goal.x(), goal.y());
        double chosenAim = TurretController.desiredDeg(chosen[0], chosen[1], chosen[2], goal.x(), goal.y());
        poseAimErr.add(now, Math.abs(TurretConstants.wrap180(chosenAim - visAim)));
        totalAimErr.add(now, Math.abs(TurretConstants.wrap180(visAim - angle)));
    }

    // ======================= VERDICT =======================
    private List<String> verdict() {
        List<String> v = new ArrayList<>();
        // Odometry + vision accuracy, from start-spot checks
        if (startChecks.isEmpty()) {
            v.add("? ODO / VISION: drive around, come back to the start spot, press gp1 A");
        } else {
            double[] last = startChecks.get(startChecks.size() - 1);
            boolean odoBad = last[1] > BAD_XY_IN || Math.abs(last[2]) > BAD_DEG;
            v.add(String.format(Locale.US, "%s ODOMETRY: %.1f in / %+.1f° off after %.0f in driven",
                    odoBad ? "X" : "ok", last[1], last[2], last[7]));
            if (!Double.isNaN(last[5])) {
                boolean visBad = last[5] > BAD_XY_IN || Math.abs(last[6]) > BAD_DEG;
                v.add(String.format(Locale.US, "%s APRILTAG/CAMERA: vision %.1f in / %+.1f° off at a KNOWN spot%s",
                        visBad ? "X" : "ok", last[5], last[6], visBad ? " -> camera mount / tag numbers" : ""));
            } else {
                v.add("? APRILTAG/CAMERA: no tags at the start check (point the Limelight at the HIVE)");
            }
            String wb = writeBackComparison();
            if (wb != null) v.add(wb);
        }
        // Fusion, compared live against vision
        if (odoVsVisionXY.count() > 10) {
            boolean worse = fusedVsVisionXY.mean() > odoVsVisionXY.mean() + 1.0
                    || fusedVsVisionH.mean() > odoVsVisionH.mean() + 1.0;
            v.add(String.format(Locale.US, "%s FUSION: fused-vs-vision %.1f in / %.1f°, odo-vs-vision %.1f in / %.1f°%s",
                    worse ? "X" : "ok", fusedVsVisionXY.mean(), fusedVsVisionH.mean(), odoVsVisionXY.mean(),
                    odoVsVisionH.mean(), worse ? " -> TeleOp correction makes it WORSE" : ""));
            if (fusedVsVisionH.mean() > BAD_DEG) {
                v.add(String.format(Locale.US, "X FUSED HEADING %.1f° off: 5%%/frame is too slow%s", fusedVsVisionH.mean(),
                        headingGateFrames > 0 ? ", and past 15° it is NEVER fixed" : ""));
            }
        }
        if (headingGateFrames > 0) {
            v.add(String.format(Locale.US, "X HEADING GATE: %d frames > 15° off - TeleOp ignores them (stuck forever)", headingGateFrames));
        }
        if (teleopWouldRelock > 0) v.add(String.format(Locale.US, "X TeleOp would have re-localized %d time(s)", teleopWouldRelock));
        // Turret mechanism
        String mech = mechanismVerdict();
        v.add(mech);
        // Control
        if (controlErr.count() > 20) {
            boolean bad = controlErr.mean() > CONTROL_BAD_DEG;
            v.add(String.format(Locale.US, "%s TURRET CONTROL: %.1f° from its own target on average%s", bad ? "X" : "ok",
                    controlErr.mean(), bad ? " -> tune / KV / limits blocking" : ""));
        }
        if (stillTotalSec > 5) {
            double rate = stillDriftDeg / stillTotalSec * 60.0;
            v.add(String.format(Locale.US, "%s IMU DRIFT standing still: %.2f°/min", rate > 0.5 ? "X" : "ok", rate));
        }
        return v;
    }

    /** Odometry drift per 100 in driven, with the write-back test on vs. off (needs a reset + check of each). */
    private String writeBackComparison() {
        double on = Double.NaN, off = Double.NaN;
        for (double[] r : startChecks) {
            if (r[7] < 50) continue; // too little driving to judge
            double per100 = r[1] / r[7] * 100.0;
            if (r[8] > 0) on = per100;
            else off = per100;
        }
        if (Double.isNaN(on) || Double.isNaN(off)) return null;
        boolean bad = on > 2 * off + 0.5;
        return String.format(Locale.US, "%s setPose WRITES: %.1f in/100in with write-back vs %.1f without%s",
                bad ? "X" : "ok", on, off, bad ? " -> the TeleOp's per-frame setPose loses motion" : "");
    }

    private String mechanismVerdict() {
        List<double[]> zeros = new ArrayList<>();
        double plus = Double.NaN, minus = Double.NaN;
        for (double[] c : checks) {
            if (c[1] == 0) zeros.add(c);
            if (c[1] == 90) plus = c[3];
            if (c[1] == -90) minus = c[3];
        }
        if (zeros.isEmpty()) return "? BELT/ENCODER: do a 0 check (gp1 dpad up, line up marks, gp1 Y)";
        StringBuilder s = new StringBuilder();
        double first = zeros.get(0)[3], lastOff = zeros.get(zeros.size() - 1)[3];
        boolean slip = Math.abs(lastOff - first) > SLIP_DEG || Math.abs(lastOff) > SLIP_DEG;
        s.append(String.format(Locale.US, "%s BELT/ENCODER: 0 mark reads %+.1f° now (first %+.1f°)", slip ? "X" : "ok", lastOff, first));
        for (double[] c : zeros) {
            if (c[4] > 0) s.append(String.format(Locale.US, ", after stress %+.1f°", c[3]));
        }
        // backlash: same angle approached from both sides
        double posSide = Double.NaN, negSide = Double.NaN;
        for (double[] c : zeros) {
            if (c[2] > 0) posSide = c[3];
            else negSide = c[3];
        }
        if (!Double.isNaN(posSide) && !Double.isNaN(negSide)) {
            double bl = Math.abs(posSide - negSide);
            s.append(String.format(Locale.US, " | backlash %.1f°%s", bl, bl > BACKLASH_DEG ? " X" : ""));
        }
        if (!Double.isNaN(plus) || !Double.isNaN(minus)) {
            double sc = Double.isNaN(plus) ? (minus - lastOff) / -90.0 : (plus - lastOff) / 90.0;
            s.append(String.format(Locale.US, " | scale %+.1f%% (TICKS_PER_TURRET_REV)", sc * 100.0));
        }
        return s.toString();
    }

    // ======================= TELEMETRY =======================
    private void addTelemetry(double now, double[] odo, double[] fused, double[] vis, double target) {
        String[] names = {"VERDICT", "POSES", "TURRET", "VISION"};
        telemetry.addData("Page (gp2 Y)", "%s   aim from %s (gp2 dpad)   write-back %s (gp1 X)",
                names[page], aim, writeBack ? "ON" : "off");
        telemetry.addData("Last event", lastEvent);
        switch (page) {
            case 0:
                for (String line : verdict()) telemetry.addLine(line);
                break;
            case 1:
                telemetry.addData("ODO", fmtPose(odo));
                telemetry.addData("FUSED", fmtPose(fused));
                telemetry.addData("VISION", vis == null ? "no fresh frame" : fmtPose(vis));
                telemetry.addData("odo-vs-vision", "%.1f in (max %.1f)  %.1f° (max %.1f)",
                        odoVsVisionXY.mean(), odoVsVisionXY.max(), odoVsVisionH.mean(), odoVsVisionH.max());
                telemetry.addData("fused-vs-vision", "%.1f in (max %.1f)  %.1f° (max %.1f)",
                        fusedVsVisionXY.mean(), fusedVsVisionXY.max(), fusedVsVisionH.mean(), fusedVsVisionH.max());
                telemetry.addData("Gates", "heading>15°: %d  jump>18in: %d  would relock: %d",
                        headingGateFrames, jumpFrames, teleopWouldRelock);
                telemetry.addData("Driven", "%.0f in, turned %.0f°   speed %.0f in/s  %.0f°/s",
                        distanceDrivenIn, turnedDeg, speedInS, turnDegS);
                for (int i = Math.max(0, startChecks.size() - 3); i < startChecks.size(); i++) {
                    double[] r = startChecks.get(i);
                    telemetry.addLine(String.format(Locale.US, "start chk %.0fs: odo %.1fin %+.1f° fused %.1fin %+.1f° vis %s%s",
                            r[0], r[1], r[2], r[3], r[4], Double.isNaN(r[5]) ? "--" :
                                    String.format(Locale.US, "%.1fin %+.1f°", r[5], r[6]), r[8] > 0 ? " WB" : ""));
                }
                break;
            case 2:
                telemetry.addData("Turret", "%.1f° (%d ticks)  target %s  mode %s", turret.angleDeg(), turret.ticks(),
                        Double.isNaN(target) ? "--" : String.format(Locale.US, "%.1f°", target), turretMode);
                telemetry.addData("Limits", "targets %.0f..%.0f°, hard %.0f..%.0f°", TurretConstants.MIN_DEG,
                        TurretConstants.MAX_DEG, TurretConstants.HARD_MIN_DEG, TurretConstants.HARD_MAX_DEG);
                telemetry.addData("Aim error", "pose %.1f°  control %.1f°  total %.1f° (vs vision)",
                        poseAimErr.mean(), controlErr.mean(), totalAimErr.mean());
                telemetry.addData("Tracking", "robot %.0f in/s, aim moving %+.0f°/s",
                        turret.robotSpeedInPerSec(), turret.targetRateDeg());
                if (turretMode == TurretMode.CHECK_HOLD) {
                    telemetry.addLine(">>> nudge with gp2 left stick until the marks line up, then gp1 Y <<<");
                }
                for (int i = Math.max(0, checks.size() - 5); i < checks.size(); i++) {
                    double[] c = checks.get(i);
                    telemetry.addLine(String.format(Locale.US, "check %.0fs @%+.0f° from %s: off %+.2f°%s",
                            c[0], c[1], c[2] > 0 ? "+" : "-", c[3], c[4] > 0 ? " (after stress)" : ""));
                }
                break;
            default:
                telemetry.addData("Tags", "%d, nearest %.0f in, latency %.0f ms", lastTagCount, lastMinRange, lastLatencyMs);
                telemetry.addData("Frames", "used %d, with heading %d (%.0f%%), blocked by spin %d", framesUsed,
                        framesWithHeading, framesUsed == 0 ? 0 : 100.0 * framesWithHeading / framesUsed, framesBlocked);
                telemetry.addData("Vision jitter (still)", stillX.n() < 10 ? "stand still 1 s with tags in view"
                        : String.format(Locale.US, "x ±%.2f in  y ±%.2f in  h ±%.2f° (%d frames)",
                        stillX.sd(), stillY.sd(), stillH.sd(), stillX.n()));
                telemetry.addData("Write-backs", "%d", writeBacks);
                break;
        }
    }

    private static String fmtPose(double[] p) {
        return String.format(Locale.US, "(%.1f, %.1f) %.1f°", p[0], p[1], Math.toDegrees(p[2]));
    }

    // ======================= LOG =======================
    private void openLog() {
        try {
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            log = new BufferedWriter(new FileWriter(new File(AppUtil.FIRST_FOLDER, "turret_diag_" + stamp + ".csv")));
            log.write("t,type,odo_x,odo_y,odo_h,fused_x,fused_y,fused_h,vis_x,vis_y,vis_h,tags,min_range,"
                    + "turret_deg,target_deg,aim,mode,writeback,driven_in,note\n");
        } catch (IOException e) {
            log = null;
        }
    }

    private void writeLog(double now, double[] o, double[] f, double[] v, double target) {
        if (log == null || now - lastLogTime < LOG_PERIOD_SEC) return;
        lastLogTime = now;
        try {
            log.write(String.format(Locale.US, "%.3f,row,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%s,%d,%.0f,%.2f,%.2f,%s,%s,%d,%.0f,\n",
                    now, o[0], o[1], Math.toDegrees(o[2]), f[0], f[1], Math.toDegrees(f[2]),
                    v == null ? ",," : String.format(Locale.US, "%.2f,%.2f,%.2f", v[0], v[1], Math.toDegrees(v[2])),
                    lastTagCount, Double.isNaN(lastMinRange) ? 0 : lastMinRange, turret.angleDeg(), target,
                    aim, turretMode, writeBack ? 1 : 0, distanceDrivenIn));
        } catch (IOException ignored) {
        }
    }

    private void event(double now, String text) {
        lastEvent = text;
        if (log == null) return;
        try {
            log.write(String.format(Locale.US, "%.3f,event,,,,,,,,,,,,,,,,,,\"%s\"\n", now, text.replace("\"", "'")));
            log.flush();
        } catch (IOException ignored) {
        }
    }

    private void closeLog() {
        if (log == null) return;
        try {
            log.close();
        } catch (IOException ignored) {
        }
    }

    // ======================= HELPERS =======================
    /** Same as BioBuzzTeleOp.estimateXY: range-weighted robot X/Y from every tag, for a given heading. */
    private static double[] estimateXY(List<TagObservation> tags, HiveTilt redTilt, HiveTilt blueTilt, double heading) {
        double sumX = 0, sumY = 0, sumW = 0;
        for (TagObservation t : tags) {
            HiveTilt tilt = t.info.hive == Hive.RED ? redTilt : blueTilt;
            double tiltRad = Math.toRadians(HiveTagGeometry.tiltForLocalizationDeg(tilt));
            double[] xy = HiveTagGeometry.robotPositionFromTag(t, tiltRad, heading);
            double w = 1.0 / (t.rangeIn * t.rangeIn);
            sumX += xy[0] * w;
            sumY += xy[1] * w;
            sumW += w;
        }
        return sumW == 0 ? null : new double[]{sumX / sumW, sumY / sumW};
    }

    private static double degDiff(double aRad, double bRad) {
        return Math.toDegrees(HiveTagGeometry.normalizeAngle(aRad - bRad));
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

    /** Values from the last STATS_WINDOW_SEC seconds: mean / max. */
    private static class Rolling {
        private final ArrayDeque<double[]> q = new ArrayDeque<>();

        void add(double t, double v) {
            q.addLast(new double[]{t, v});
            while (!q.isEmpty() && t - q.peekFirst()[0] > STATS_WINDOW_SEC) q.removeFirst();
        }

        double mean() {
            if (q.isEmpty()) return 0;
            double s = 0;
            for (double[] e : q) s += e[1];
            return s / q.size();
        }

        double max() {
            double m = 0;
            for (double[] e : q) m = Math.max(m, e[1]);
            return m;
        }

        int count() {
            return q.size();
        }

        void clear() {
            q.clear();
        }
    }

    /** Running mean / standard deviation. */
    private static class Welford {
        private int n = 0;
        private double mean = 0, m2 = 0;

        void add(double x) {
            n++;
            double d = x - mean;
            mean += d / n;
            m2 += d * (x - mean);
        }

        double sd() {
            return n < 2 ? 0 : Math.sqrt(m2 / (n - 1));
        }

        int n() {
            return n;
        }

        void clear() {
            n = 0;
            mean = 0;
            m2 = 0;
        }
    }
}
