package org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.pedro.Constants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.biobuzz.util.BulkReader;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;

/**
 * TURRET FIX - RED, PINPOINT ODOMETRY + LIMELIGHT FIXES: drive around, the turret always points at the inside of
 * a red HIVE cell, picked by which half of the field the robot is in:
 *   robot Y > 72 (far / red wall half)  -> RED WALL cell (tags 30-33)
 *   robot Y < 72 (audience half)        -> AUDIENCE cell (tags 34-37)
 * Targets are the estimated cell centers in this file (RED_WALL_TARGET / AUDIENCE_TARGET): red wall (59.25, 87.44),
 * audience (59.25, 56.56). Nothing else (no Limelight, no tag tables) is needed.
 * It only switches after crossing the Y = 72 line by SIDE_HYSTERESIS_IN, so it doesn't flip back and forth on it.
 *
 * NO PID at all (not in this code, not in the motor hub) and no TurretController: every loop it works out the turret
 * angle that points at the HIVE, picks the equivalent angle (+/- 360) that fits inside the limits and is closest to
 * where it is already going (the "wrapping"), converts it to encoder ticks, and then:
 *   - more than RESTART_TICKS away  -> turn toward it at a FIXED power (TURRET_POWER = 0.3)
 *   - within STOP_TICKS             -> power 0 (BRAKE holds it), and stays stopped until it is RESTART_TICKS off again
 * The motor runs RUN_WITHOUT_ENCODER (the encoder is only read), so the hub runs no control loop of its own.
 *
 * BOUNDARIES (TurretConstants, the same numbers BioBuzzTeleOp (Red) uses), checked every loop, in this order of trust:
 *   1. the target is never outside MIN_DEG .. MAX_DEG (-265 .. +115 deg = -294 .. +128 ticks)
 *   2. within EDGE_SLOW_TICKS of a hard stop, power TOWARD that stop shrinks, down to EDGE_MIN_POWER at the stop
 *   3. at or past a hard stop (-300 / +133 ticks) power toward it is ZERO; only moving back inward is allowed
 *
 * BEFORE PRESSING INIT
 *   1. Robot at START: center (28.9, 133.5), FACING THE AUDIENCE (heading 270).
 *   2. Turret pointing straight out the robot FRONT: INIT makes that turret position 0 ticks.
 *   3. Robot still while the Pinpoint calibrates.
 *
 * gamepad1
 *   left stick / right stick X - drive (robot-centric) / turn      right bumper - slow
 *   A - auto aim on / off (off = go to 0 ticks and stay there)
 *   B - reset the pose to START (put the robot back on the start spot first)
 */
@TeleOp(name = "Turret Fix - Odo Aim (Red)", group = "Turret Fix")
public class TurretFixOdoAim extends LinearOpMode {

    /** Start spot: center of the robot, facing the audience. */
    public static final Pose START = new Pose(28.9, 133.5, Math.toRadians(270));
    // ======================= HIVE TARGETS (estimated from the competition manual) =======================
    // Red HIVE line X = 72 - 25.5/2 = 59.25 (Fig 9-10). Cell centers along the HIVE = pivot line Y 72 +/- (42.91 - 12.04)/2
    // = +/-15.44 (Fig 9-9). Nudge these if shots land consistently to one side.
    /** Robot on the far / red wall half (Y > 72): RED WALL cell, tags 30-33. */
    public static final double RED_WALL_TARGET_X = 59.25, RED_WALL_TARGET_Y = 87.44;
    /** Robot on the audience half (Y < 72): AUDIENCE cell, tags 34-37. */
    public static final double AUDIENCE_TARGET_X = 59.25, AUDIENCE_TARGET_Y = 56.56;
    /** Field half line that decides the side (the field is 144 in deep). */
    public static final double HALF_LINE_Y = 72.0;
    /** Robot must be this far past the half line before the target switches sides. */
    public static final double SIDE_HYSTERESIS_IN = 3.0;

    /** true = aiming at the RED WALL cell, false = the AUDIENCE cell. Starts from START's side. */
    private boolean redWallSide = START.y() > HALF_LINE_Y;
    private double targetX = RED_WALL_TARGET_X, targetY = RED_WALL_TARGET_Y;

    /** Pick the cell for the robot's field Y (with hysteresis) and set targetX / targetY. */
    private void updateSide(double robotY) {
        if (robotY > HALF_LINE_Y + SIDE_HYSTERESIS_IN) redWallSide = true;
        else if (robotY < HALF_LINE_Y - SIDE_HYSTERESIS_IN) redWallSide = false;
        targetX = redWallSide ? RED_WALL_TARGET_X : AUDIENCE_TARGET_X;
        targetY = redWallSide ? RED_WALL_TARGET_Y : AUDIENCE_TARGET_Y;
    }

    // ======================= TURRET =======================
    /**
     * false = FIXED power below (no PID). true = TurretFixPidf with the coefficients tuned in "Turret Fix - PIDF Tuner"
     * (paste its line into TurretFixPidf first). The same boundaries apply either way.
     */
    public static final boolean USE_PIDF = true;
    /** The one and only turret power in FIXED mode: no PID. */
    public static final double TURRET_POWER = 0.3;
    /** Stop (power 0, BRAKE) within this many ticks of the target (400 ticks = one turret turn: 3 ticks = 2.7 deg). */
    public static final int STOP_TICKS = 3;
    /** Once stopped, only start moving again when the target is more than this far away (no buzzing). */
    public static final int RESTART_TICKS = 6;
    /** Within this many ticks of a hard stop, power toward it is scaled down (30 ticks = 27 deg). */
    public static final double EDGE_SLOW_TICKS = 30;
    /** Smallest power toward a stop while still inside it (enough to creep, not to slam). 0 once AT the stop. */
    public static final double EDGE_MIN_POWER = 0.08;

    // Drive feel - same as BioBuzzTeleOp
    private static final double SLOW_SCALE = 0.4;
    private static final double TURN_POWER = 3.0, TURN_MAX = 0.9, TURN_DEADBAND = 0.05;
    private static final double DRIVE_EXPO = 0.4, DRIVE_DEADBAND = 0.05;

    private DcMotorEx turret;
    private double targetDeg = 0;   // last chosen turret angle (continuous degrees)
    private int targetTicks = 0;
    private boolean moving = false; // false = stopped at the target (waiting for it to be RESTART_TICKS off)
    private boolean edgeSlowed = false, edgeBlocked = false;
    private double lastPower = 0;
    private final TurretFixPidf pid = new TurretFixPidf(); // only used when USE_PIDF

    /** Fixed power toward the target: +/-TURRET_POWER or 0. No PID - the size of the error does not change it. */
    private double fixedPower(int errorTicks) {
        int away = Math.abs(errorTicks);
        if (moving && away <= STOP_TICKS) moving = false;      // arrived: stop
        else if (!moving && away > RESTART_TICKS) moving = true; // target moved away: go again
        return moving ? Math.signum(errorTicks) * TURRET_POWER : 0;
    }

    /**
     * Safety on top of everything: power TOWARD a hard stop shrinks inside EDGE_SLOW_TICKS of it and is zero at or
     * past it. Power AWAY from a stop (back inward) is never limited.
     */
    private double respectBoundaries(double power, int nowTicks) {
        double minStop = TurretConstants.HARD_MIN_DEG / 360.0 * TurretConstants.TICKS_PER_TURRET_REV; // -300
        double maxStop = TurretConstants.HARD_MAX_DEG / 360.0 * TurretConstants.TICKS_PER_TURRET_REV; // +133.3
        double room = power > 0 ? maxStop - nowTicks : power < 0 ? nowTicks - minStop : Double.MAX_VALUE;
        edgeSlowed = edgeBlocked = false;
        if (power == 0) return 0;
        if (room <= 0) {
            edgeBlocked = true;
            return 0;
        }
        if (room < EDGE_SLOW_TICKS) {
            edgeSlowed = true;
            double scale = room / EDGE_SLOW_TICKS; // 1 at the edge of the slow zone -> 0 at the stop
            double p = Math.max(EDGE_MIN_POWER, Math.abs(power) * scale);
            return Math.signum(power) * Math.min(Math.abs(power), p);
        }
        return power;
    }

    // ======================= LIMELIGHT POSE FIXES (only on clear images) =======================
    private static final int MIN_TAGS = 3;               // clear image = 3+ red HIVE tags ...
    private static final double MAX_RANGE_IN = 90;       // ... none farther than this
    private static final long MAX_STALENESS_MS = 100;    // ... and a fresh frame
    private static final double MAX_FIT_IN = 1.5;        // tags must line up within this (bad read otherwise)
    private static final double MAX_JUMP_IN = 24;        // farther than this from odometry = bad read
    private static final double WINDOW_SEC = 0.5;        // good frames are averaged over this window ...
    private static final int MIN_FRAMES = 3;             // ... and need this many that AGREE:
    private static final double AGREE_IN = 3.0, AGREE_DEG = 3.0;

    private Limelight3A limelight;
    private final com.qualcomm.robotcore.util.ElapsedTime visionClock = new com.qualcomm.robotcore.util.ElapsedTime();
    private final ArrayDeque<double[]> goodFrames = new ArrayDeque<>(); // {t, x, y, h, weight}
    private int visionUpdates = 0;
    private String visionStatus = "waiting";

    /** Reads the Limelight; on a run of clear, agreeing frames, sets the robot pose to their weighted average. */
    private void visionUpdate(Follower follower) {
        double now = visionClock.seconds();
        while (!goodFrames.isEmpty() && now - goodFrames.peekFirst()[0] > WINDOW_SEC) goodFrames.removeFirst();
        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid() || r.getStaleness() > MAX_STALENESS_MS) { visionStatus = "no fresh frame  (" + visionUpdates + " updates)"; return; }

        List<Integer> ids = new ArrayList<>();
        List<double[]> rob = new ArrayList<>(); // {forward, left, height, range}
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            int id = f.getFiducialId();
            if (TurretFixField.cellSign(id) == 0 || f.getTargetPoseCameraSpace() == null) continue;
            Position p = f.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
            double range = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (p.z <= 0 || range > MAX_RANGE_IN) continue;
            double[] c = TurretFixField.cameraToRobot(p.x, p.y, p.z);
            ids.add(id);
            rob.add(new double[]{c[0], c[1], c[2], range});
        }
        if (ids.size() < MIN_TAGS) { visionStatus = ids.size() + " tags (need " + MIN_TAGS + ")  (" + visionUpdates + " updates)"; return; }

        int[] idArr = new int[ids.size()];
        double[] heights = new double[ids.size()];
        for (int i = 0; i < idArr.length; i++) { idArr[i] = ids.get(i); heights[i] = rob.get(i)[2]; }
        double[][] table = TurretFixField.pickTable(idArr, heights);
        if (table == null) { visionStatus = "no tag table"; return; }
        List<double[]> fl = new ArrayList<>(), xy = new ArrayList<>();
        List<Double> w = new ArrayList<>();
        for (int i = 0; i < idArr.length; i++) {
            double[] t = TurretFixField.tag(table, idArr[i]);
            if (t == null) continue;
            fl.add(new double[]{rob.get(i)[0], rob.get(i)[1]});
            xy.add(new double[]{t[0], t[1]});
            w.add(1.0 / (rob.get(i)[3] * rob.get(i)[3]));
        }
        double[] wa = new double[w.size()];
        for (int i = 0; i < wa.length; i++) wa[i] = w.get(i);
        double[] v = TurretFixField.solvePose(fl.toArray(new double[0][]), xy.toArray(new double[0][]), wa);
        if (v == null || v[3] > MAX_FIT_IN) { visionStatus = "rejected: tags don't line up  (" + visionUpdates + " updates)"; return; }
        Pose odo = follower.pose();
        if (Math.hypot(v[0] - odo.x(), v[1] - odo.y()) > MAX_JUMP_IN) { visionStatus = "rejected: too far from odometry  (" + visionUpdates + " updates)"; return; }

        goodFrames.addLast(new double[]{now, v[0], v[1], v[2], 1.0 / (v[3] * v[3] + 0.25)});
        if (goodFrames.size() < MIN_FRAMES) { visionStatus = "good frames " + goodFrames.size() + "/" + MIN_FRAMES + "  (" + visionUpdates + " updates)"; return; }

        // weighted average (heading via sin/cos), then require every frame to agree with it
        double sw = 0, sx = 0, sy = 0, ss = 0, sc = 0;
        for (double[] g : goodFrames) { sw += g[4]; sx += g[4] * g[1]; sy += g[4] * g[2]; ss += g[4] * Math.sin(g[3]); sc += g[4] * Math.cos(g[3]); }
        double mx = sx / sw, my = sy / sw, mh = Math.atan2(ss, sc);
        for (double[] g : goodFrames) {
            double dh = Math.toDegrees(Math.abs(Math.atan2(Math.sin(g[3] - mh), Math.cos(g[3] - mh))));
            if (Math.hypot(g[1] - mx, g[2] - my) > AGREE_IN || dh > AGREE_DEG) {
                visionStatus = "frames disagree (moving?)  (" + visionUpdates + " updates)";
                goodFrames.removeFirst(); // drop the oldest and keep collecting
                return;
            }
        }
        follower.setPose(new Pose(mx, my, mh));
        goodFrames.clear();
        visionUpdates++;
        visionStatus = String.format(java.util.Locale.US, "UPDATED to (%.1f, %.1f) %.1f°  (%d updates)", mx, my,
                Math.toDegrees(mh), visionUpdates);
    }

    @Override
    public void runOpMode() {
        turret = hardwareMap.get(DcMotorEx.class, TurretConstants.TURRET_MOTOR_NAME);
        turret.setDirection(TurretConstants.TURRET_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); // turret position 0 = where it is now (FRONT)
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);    // raw power, no hub control loop; encoder still read
        turret.setPower(0);                                     // nothing moves during INIT

        telemetry.addLine("Calibrating Pinpoint - keep the robot STILL");
        telemetry.update();
        Follower follower = Constants.create(hardwareMap);
        follower.setPose(START);
        BulkReader bulk = new BulkReader(hardwareMap); // after Constants.create (it sets AUTO caching)
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(TurretFixField.APRILTAG_PIPELINE);
        limelight.start();

        while (opModeInInit()) {
            bulk.update();
            follower.update();
            Pose p = follower.pose();
            telemetry.addLine("Robot at (28.9, 133.5) facing the audience? Turret facing the FRONT?");
            telemetry.addData("Pose", "(%.1f, %.1f) %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Turret", "%d ticks", turret.getCurrentPosition());
            telemetry.update();
        }

        boolean autoAim = true;
        while (opModeIsActive()) {
            bulk.update();

            double s = gamepad1.right_bumper ? SLOW_SCALE : 1.0;
            double fwd = -gamepad1.left_stick_y, strafe = -gamepad1.left_stick_x;
            double g = driveGain(Math.hypot(fwd, strafe));
            follower.manual(fwd * g * s, strafe * g * s, turnCurve(-gamepad1.right_stick_x) * s);
            follower.update();

            if (gamepad1.aWasPressed()) autoAim = !autoAim;
            if (gamepad1.bWasPressed()) follower.setPose(START);
            visionUpdate(follower);
            Pose pose = follower.pose();

            // 1. Turret angle (robot-relative, -180..180) that points at the HIVE
            updateSide(pose.y());
            double desired = desiredDeg(pose.x(), pose.y(), pose.heading());
            // 2. Wrapping: the equivalent angle inside the limits, closest to where the turret is already going
            targetDeg = autoAim ? chooseWrapped(desired, targetDeg) : 0;
            // 3. Ticks, kept inside the AIM limits (inside the hard stops), then fixed power toward it
            targetTicks = (int) Math.max(degToTicks(TurretConstants.MIN_DEG),
                    Math.min(degToTicks(TurretConstants.MAX_DEG), Math.round(targetDeg / 360.0 * TurretConstants.TICKS_PER_TURRET_REV)));
            int now = turret.getCurrentPosition();
            double power = USE_PIDF
                    ? pid.update(targetTicks, now, turret.getVelocity())           // boundaries applied inside
                    : respectBoundaries(fixedPower(targetTicks - now), now);
            turret.setPower(power);
            lastPower = power;

            telemetry.addData("Auto aim (A)", autoAim ? "ON - pointing at the red HIVE" : "OFF - going to 0");
            telemetry.addData("Target cell", "%s (tags %s) - robot is on the %s side of Y = 72",
                    redWallSide ? "RED WALL" : "AUDIENCE", redWallSide ? "30-33" : "34-37",
                    redWallSide ? "red wall / far" : "audience");
            telemetry.addData("Turret control", USE_PIDF ? "PIDF  " + pid.terms()
                    : String.format(java.util.Locale.US, "FIXED %.2f power (no PID)", TURRET_POWER));
            telemetry.addData("Pose (B = reset)", "(%.1f, %.1f) %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Limelight", visionStatus);
            telemetry.addData("Aim point", "(%.1f, %.1f), %.1f in away, %+.1f° from robot front", targetX, targetY,
                    Math.hypot(targetX - pose.x(), targetY - pose.y()), desired);
            telemetry.addData("Turret target", "%+.1f°  = %+d ticks", targetDeg, targetTicks);
            telemetry.addData("Turret now", "%+d ticks (%+.1f°)  off by %+d ticks  power %.2f%s", now,
                    TurretConstants.ticksToDeg(now), targetTicks - now, lastPower,
                    !moving ? "  (there)" : edgeSlowed ? "  (SLOWED near a stop)" : edgeBlocked ? "  (BLOCKED at a stop)" : "");
            telemetry.addData("Limits", "aim %+.0f .. %+.0f°, hard stops %+d .. %+d ticks",
                    TurretConstants.MIN_DEG, TurretConstants.MAX_DEG,
                    degToTicks(TurretConstants.HARD_MIN_DEG), degToTicks(TurretConstants.HARD_MAX_DEG));
            telemetry.update();
        }
        turret.setPower(0);
        limelight.stop();
    }

    /** Robot-relative turret angle (-180..180, + = counter-clockwise) from the turret's spot to the chosen cell. */
    private double desiredDeg(double x, double y, double h) {
        double tx = x + TurretConstants.TURRET_FORWARD_IN * Math.cos(h) - TurretConstants.TURRET_LEFT_IN * Math.sin(h);
        double ty = y + TurretConstants.TURRET_FORWARD_IN * Math.sin(h) + TurretConstants.TURRET_LEFT_IN * Math.cos(h);
        double fieldDeg = Math.toDegrees(Math.atan2(targetY - ty, targetX - tx));
        return TurretConstants.wrap180(fieldDeg - Math.toDegrees(h));
    }

    /**
     * Of desired + k*360, the one inside MIN_DEG..MAX_DEG closest to the previous target (so it never spins the long
     * way round, and never flips between two equal choices). If none fits, the nearer limit.
     */
    private static double chooseWrapped(double desired, double previous) {
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double c = desired + 360.0 * k;
            if (c < TurretConstants.MIN_DEG || c > TurretConstants.MAX_DEG) continue;
            if (Double.isNaN(best) || Math.abs(c - previous) < Math.abs(best - previous)) best = c;
        }
        if (!Double.isNaN(best)) return best;
        return Math.abs(previous - TurretConstants.MIN_DEG) < Math.abs(previous - TurretConstants.MAX_DEG)
                ? TurretConstants.MIN_DEG : TurretConstants.MAX_DEG;
    }

    static long degToTicks(double deg) {
        return Math.round(deg / 360.0 * TurretConstants.TICKS_PER_TURRET_REV);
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
