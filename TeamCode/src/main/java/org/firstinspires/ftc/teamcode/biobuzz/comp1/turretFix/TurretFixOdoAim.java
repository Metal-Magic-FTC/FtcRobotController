package org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.FusionLocalizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.advanced.Flywheel;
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
 *   X - Limelight on / off. Pose = Pinpoint, with Limelight X/Y blended in by Pedro's Kalman filter
 *       (FusionLocalizer, time-stamped at capture). Heading always comes from the Pinpoint gyro.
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

    // ======================= LAUNCHER =======================
    /** Flywheel (wheel) RPM, held all match after START. Same controller as BioBuzzTeleOp (launcher/advanced/Flywheel). */
    public static final double LAUNCHER_RPM = 1700;
    private final Flywheel launcher = new Flywheel();
    /** Turret stops correcting inside this many ticks (1 tick = 0.9 deg). Raise to 2 if it buzzes at rest. */
    public static final double AIM_TOLERANCE_TICKS = 1.0;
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

    // ======================= LIMELIGHT -> PEDRO KALMAN FILTER (FusionLocalizer) =======================
    /*
     * The Pinpoint drives the pose. Pedro's FusionLocalizer (a Kalman filter that keeps a short pose history) blends
     * in Limelight X/Y. Each Limelight frame is stamped with the moment the picture was TAKEN, so the filter compares
     * it with where the robot WAS then and carries the correction forward to now. (The old code compared a 40-80 ms
     * old picture with the current pose: while turning that pushed the pose sideways and the heading the wrong way.)
     * HEADING IS NEVER MEASURED: the Pinpoint gyro is trusted, so no Limelight frame can rotate the robot.
     *
     * A frame is used only if ALL of these hold (otherwise it is skipped; the Limelight telemetry line says why):
     *   1. fresh, a new frame, and its capture time is still inside the filter's history
     *   2. robot turning slower than MAX_TURN_DPS and driving slower than MAX_SPEED_IPS (blur, timing error)
     *   3. HIVE AT REST: tag heights match one resting table within MAX_HEIGHT_ERR_IN, the same table for SETTLE_SEC
     *   4. MIN_TAGS+ red HIVE tags, each within MAX_RANGE_IN and seen within MAX_VIEW_DEG of face-on
     *   5. the tags agree with each other on where the robot is, within MAX_SPREAD_IN
     *   6. within GATE_IN of where the filter thinks the robot was at that moment (else: outlier). If the Limelight
     *      keeps disagreeing the SAME way (RECOVER_FRAMES in a row over RECOVER_SEC) the robot really was knocked:
     *      the pose is moved there.
     *
     * WHY MID-TILT FRAMES ARE THROWN AWAY (not solved for the tilt angle):
     *   - Our tag positions are only known at the two resting angles. Mid-tilt, the angle would have to be estimated
     *     from the tag HEIGHTS the camera sees. Heights are the Limelight's worst axis (about +/-1 in at 60 in), and the
     *     tag height changes 14.27 * cos(t) = about 12 in per radian of tilt, so the tilt is only good to about +/-5 deg.
     *   - A moving HIVE swings at well over 100 deg/s: the tags move about 1 in during one 20-30 ms exposure (blur) and
     *     several degrees between capture and timestamp, so the tag corners themselves are wrong.
     *   - It lasts well under a second, and the Pinpoint is accurate over that time. Skipping it loses nothing; using
     *     it risks exactly the kind of bad correction this code exists to prevent.
     *   - The HIVE also bounces when it lands, hence SETTLE_SEC of steady resting frames before anything is used.
     */
    private static final long MAX_STALENESS_MS = 100;
    private static final double MAX_TURN_DPS = 90;        // turning faster: skip (timing error x range = position error)
    private static final double MAX_SPEED_IPS = 50;       // driving faster: skip
    private static final double MAX_HEIGHT_ERR_IN = 2.0;  // mean tag height off the resting table: HIVE not at rest
    private static final double SETTLE_SEC = 0.5;         // resting table must hold this long before frames count
    private static final double LOST_SEC = 1.0;           // tags unseen this long: HIVE may have moved, settle again
    private static final int MIN_TAGS = 2;
    private static final double MAX_RANGE_IN = 90;
    private static final double MAX_VIEW_DEG = 60;        // tag seen more edge-on than this: depth unreliable, skip tag
    private static final double MAX_SPREAD_IN = 2.5;      // tags disagree on the robot spot by more: bad frame
    private static final double GATE_IN = 6;              // farther than this from the filter: outlier
    private static final int RECOVER_FRAMES = 8;          // ... unless this many outliers in a row ...
    private static final double RECOVER_SEC = 0.4;        // ... over at least this long ...
    private static final double RECOVER_AGREE_IN = 3;     // ... all agree with each other: robot was knocked, move it
    private static final double MEAS_PERIOD_SEC = 0.05;   // at most 20 measurements a second (frames are correlated)

    // Kalman filter numbers (variances: in^2, rad^2)
    private static final double START_VAR_IN2 = 1.0;     // start spot placed by hand to about +/-1 in
    private static final double START_VAR_RAD2 = 1e-4;   // ... and about +/-0.6 deg
    private static final double DRIFT_VAR_PER_IN = 0.005; // Pinpoint position uncertainty grows this much per inch driven
    private static final double DRIFT_VAR_PER_RAD = 1e-6; // gyro: essentially perfect
    private static final int HISTORY_SIZE = 250;          // loops of pose history (must cover the camera delay)
    private static final double SIGMA_AT_48_IN = 0.75;    // Limelight position noise at 48 in (grows with range^2)
    private static final double TIME_SIGMA_SEC = 0.01;    // uncertainty of the frame timestamp

    private Limelight3A limelight;
    private FusionLocalizer fusion;
    private PinpointLocalizer pinpoint;
    private boolean visionOn = true;                      // gamepad1 X
    private final ElapsedTime visionClock = new ElapsedTime();
    /** Own copy of recent fused poses {nanoTime, x, y, heading} to look up "where was the robot at capture time". */
    private final ArrayDeque<double[]> poseHistory = new ArrayDeque<>();
    private final ArrayDeque<double[]> outliers = new ArrayDeque<>(); // {t, dx, dy}
    private double[][] restTable = null;
    private double restSince = 0, lastTagsSeen = -1e9, lastMeasTime = -1e9;
    private double lastFrameTs = Double.NaN;
    private int measurements = 0, rejectedOutlier = 0, relocations = 0, duplicates = 0;
    private String visionStatus = "waiting";
    private double lastSigma = Double.NaN;

    /** Call every loop right after follower.update(). */
    private void recordPose(Pose p) {
        long now = System.nanoTime();
        poseHistory.addLast(new double[]{now, p.x(), p.y(), p.heading()});
        while (poseHistory.size() > 2 && now - poseHistory.peekFirst()[0] > 600_000_000L) poseHistory.removeFirst();
    }

    /** Fused pose {x, y, heading} at a past nanoTime (linear between stored loops), or null if not stored. */
    private double[] poseAt(long t) {
        double[] prev = null;
        for (double[] e : poseHistory) {
            if (e[0] >= t) {
                if (prev == null) return e[0] - t < 20_000_000L ? new double[]{e[1], e[2], e[3]} : null;
                double r = (t - prev[0]) / (e[0] - prev[0]);
                double dh = Math.atan2(Math.sin(e[3] - prev[3]), Math.cos(e[3] - prev[3]));
                return new double[]{prev[1] + r * (e[1] - prev[1]), prev[2] + r * (e[2] - prev[2]), prev[3] + r * dh};
            }
            prev = e;
        }
        return null;
    }

    /** Reads the Limelight and, for a clean frame, hands a time-stamped X/Y measurement to the Kalman filter. */
    private void visionUpdate(Follower follower) {
        double now = visionClock.seconds();
        String tally = String.format(java.util.Locale.US, "  [%d used, %d outliers, %d relocations, %d repeats]",
                measurements, rejectedOutlier, relocations, duplicates);
        if (!visionOn) {
            visionStatus = "OFF (gamepad1 X)";
            return;
        }
        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid() || r.getStaleness() > MAX_STALENESS_MS) {
            visionStatus = "no fresh frame" + tally;
            return;
        }
        // DE-DUPLICATION: the SDK fetches results ~100x/s and stamps each FETCH with the hub clock, so the same camera
        // frame can arrive several times with different hub stamps. The Limelight's own frame timestamp ("ts") only
        // changes with a new picture: use it. Only the first fetch of a frame is used (its staleness is the smallest,
        // so its capture time is the most accurate).
        double frameTs = r.getTimestamp();
        if (frameTs == lastFrameTs) {
            duplicates++;
            return;
        }
        lastFrameTs = frameTs;
        double delayMs = r.getStaleness() + r.getCaptureLatency() + r.getTargetingLatency();
        long captureNanos = System.nanoTime() - (long) (delayMs * 1e6);

        // ---- 3D tag positions in the robot frame ----
        List<Integer> ids = new ArrayList<>();
        List<double[]> rob = new ArrayList<>(); // {forward, left, height, range}
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            int id = f.getFiducialId();
            if (TurretFixField.cellSign(id) == 0 || f.getTargetPoseCameraSpace() == null) continue;
            Position p = f.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
            double range = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (p.z <= 0) continue;
            double[] c = TurretFixField.cameraToRobot(p.x, p.y, p.z);
            ids.add(id);
            rob.add(new double[]{c[0], c[1], c[2], range});
        }
        if (ids.isEmpty()) {
            visionStatus = "no red HIVE tags" + tally;
            return;
        }

        // ---- 3. HIVE at rest? (checked on every frame with tags, so the settle timer is honest) ----
        int n0 = ids.size();
        int[] idArr = new int[n0];
        double[] heights = new double[n0];
        for (int i = 0; i < n0; i++) {
            idArr[i] = ids.get(i);
            heights[i] = rob.get(i)[2];
        }
        if (now - lastTagsSeen > LOST_SEC) restTable = null; // could have tipped while we weren't looking
        lastTagsSeen = now;
        double[][] table = TurretFixField.pickTable(idArr, heights);
        double heightErr = table == null ? Double.POSITIVE_INFINITY : TurretFixField.heightError(table, idArr, heights);
        if (heightErr > MAX_HEIGHT_ERR_IN) {
            restTable = null;
            visionStatus = String.format(java.util.Locale.US, "HIVE moving (heights off %.1f in) - skipped", heightErr) + tally;
            return;
        }
        if (table != restTable) {
            restTable = table;
            restSince = now;
        }
        if (now - restSince < SETTLE_SEC) {
            visionStatus = "HIVE settling (" + TurretFixField.tableName(table) + ")" + tally;
            return;
        }

        // ---- 2. robot motion ----
        Velocity vel = follower.velocity();
        double speed = Math.hypot(vel.vx, vel.vy), turnDps = Math.toDegrees(Math.abs(vel.omega));
        if (turnDps > MAX_TURN_DPS || speed > MAX_SPEED_IPS) {
            visionStatus = String.format(java.util.Locale.US, "moving too fast (%.0f in/s, %.0f deg/s)", speed, turnDps) + tally;
            return;
        }
        if (now - lastMeasTime < MEAS_PERIOD_SEC) return;

        // ---- 1. where the filter thinks the robot was when the picture was taken ----
        double[] past = poseAt(captureNanos);
        if (past == null) {
            visionStatus = String.format(java.util.Locale.US, "frame older than the history (%.0f ms)", delayMs) + tally;
            return;
        }
        double c = Math.cos(past[2]), s = Math.sin(past[2]);
        double camX = past[0] + c * TurretFixField.CAM_FORWARD - s * TurretFixField.CAM_LEFT;
        double camY = past[1] + s * TurretFixField.CAM_FORWARD + c * TurretFixField.CAM_LEFT;
        // tag stickers face the tiles, tilted with the HIVE: outward normal (0, sin t, -cos t), t = +30 red wall up
        double tilt = Math.toRadians(table == TurretFixField.TAGS_RED_WALL_UP ? 30 : -30);
        double ny = Math.sin(tilt), nz = -Math.cos(tilt);

        // ---- 4. each usable tag -> where it says the robot was (heading from the gyro at capture time) ----
        List<double[]> est = new ArrayList<>(); // {x, y, weight, range}
        for (int i = 0; i < n0; i++) {
            double[] t = TurretFixField.tag(table, idArr[i]);
            if (t == null) continue;
            double[] o = rob.get(i);
            if (o[3] > MAX_RANGE_IN) continue;
            double dx = camX - t[0], dy = camY - t[1], dz = TurretFixField.CAM_HEIGHT - t[2];
            double cosView = (ny * dy + nz * dz) / Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (cosView < Math.cos(Math.toRadians(MAX_VIEW_DEG))) continue; // too edge-on
            double x = t[0] - (c * o[0] - s * o[1]);
            double y = t[1] - (s * o[0] + c * o[1]);
            est.add(new double[]{x, y, cosView / (o[3] * o[3]), o[3]});
        }
        if (est.size() < MIN_TAGS) {
            visionStatus = est.size() + " usable tags (need " + MIN_TAGS + ", within " + (int) MAX_RANGE_IN
                    + " in and " + (int) MAX_VIEW_DEG + " deg of face-on)" + tally;
            return;
        }
        double sw = 0, mx = 0, my = 0, mr = 0;
        for (double[] e : est) {
            sw += e[2];
            mx += e[2] * e[0];
            my += e[2] * e[1];
            mr += e[2] * e[3];
        }
        mx /= sw;
        my /= sw;
        mr /= sw;
        double spread = 0;
        for (double[] e : est) spread = Math.max(spread, Math.hypot(e[0] - mx, e[1] - my));
        // ---- 5. tags agree? ----
        if (spread > MAX_SPREAD_IN) {
            visionStatus = String.format(java.util.Locale.US, "tags disagree by %.1f in - skipped", spread) + tally;
            return;
        }

        // ---- 6. outlier gate against the filter at capture time ----
        double ix = mx - past[0], iy = my - past[1], innov = Math.hypot(ix, iy);
        if (innov > GATE_IN) {
            rejectedOutlier++;
            outliers.addLast(new double[]{now, ix, iy});
            while (outliers.size() > RECOVER_FRAMES) outliers.removeFirst();
            if (outliers.size() == RECOVER_FRAMES && now - outliers.peekFirst()[0] >= RECOVER_SEC
                    && now - outliers.peekFirst()[0] < 3 * RECOVER_SEC) {
                double ax = 0, ay = 0;
                for (double[] o : outliers) {
                    ax += o[1] / RECOVER_FRAMES;
                    ay += o[2] / RECOVER_FRAMES;
                }
                boolean agree = true;
                for (double[] o : outliers) agree &= Math.hypot(o[1] - ax, o[2] - ay) <= RECOVER_AGREE_IN;
                if (agree) { // knocked: move the pose by the agreed offset (heading kept)
                    Pose cur = follower.pose();
                    follower.setPose(new Pose(cur.x() + ax, cur.y() + ay, cur.heading()));
                    poseHistory.clear();
                    outliers.clear();
                    relocations++;
                    visionStatus = String.format(java.util.Locale.US, "RELOCATED by (%+.1f, %+.1f) in", ax, ay) + tally;
                    return;
                }
            }
            visionStatus = String.format(java.util.Locale.US, "outlier: %.1f in from the filter - skipped", innov) + tally;
            return;
        }
        outliers.clear();

        // ---- measurement variance: range, tag count, spread, motion during the timestamp uncertainty ----
        double sigma = SIGMA_AT_48_IN * (mr / 48.0) * (mr / 48.0) / Math.sqrt(est.size());
        double motion = TIME_SIGMA_SEC * (speed + mr * Math.abs(vel.omega));
        double var = sigma * sigma + motion * motion + spread * spread / 4 + 0.01;
        fusion.addMeasurement(new Pose(mx, my, Double.NaN), captureNanos, new Pose(var, var, 1.0));
        lastMeasTime = now;
        lastSigma = Math.sqrt(var);
        measurements++;
        visionStatus = String.format(java.util.Locale.US, "USED %d tags, %.1f in off, +/-%.2f in, %.0f ms old",
                est.size(), innov, lastSigma, delayMs) + tally;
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
        // Same parts as Constants.create(), but the Pinpoint is wrapped in Pedro's Kalman filter (FusionLocalizer)
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        pinpoint = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        fusion = new FusionLocalizer(pinpoint,
                new Pose(START_VAR_IN2, START_VAR_IN2, START_VAR_RAD2),
                new Pose(DRIFT_VAR_PER_IN, DRIFT_VAR_PER_IN, DRIFT_VAR_PER_RAD),
                new Pose(1, 1, 1), // default measurement variance (every measurement passes its own)
                HISTORY_SIZE);
        Follower follower = new Follower(fusion, new Mecanum(hardwareMap, Constants.drivetrainConfig),
                new Foresight(Constants.foresightConfig));
        follower.setPose(START);
        pid.tolerance = AIM_TOLERANCE_TICKS;
        launcher.init(hardwareMap); // "launchMotor"; sets AUTO caching, so it goes BEFORE the BulkReader
        launcher.stopMotors();      // spins up only after START
        BulkReader bulk = new BulkReader(hardwareMap); // after the AUTO caching above (it switches to MANUAL)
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
            recordPose(follower.pose());

            if (gamepad1.aWasPressed()) autoAim = !autoAim;
            if (gamepad1.xWasPressed()) visionOn = !visionOn; // Limelight pose fixes on / off
            if (gamepad1.bWasPressed()) {
                follower.setPose(START);
                poseHistory.clear();
            }
            visionUpdate(follower);
            Pose pose = follower.pose();
            Velocity vel = follower.velocity();

            // 1. Turret angle (robot-relative, -180..180) that points at the HIVE
            updateSide(pose.y());
            double desired = desiredDeg(pose.x(), pose.y(), pose.heading());
            // 2. Wrapping: the equivalent angle inside the limits, closest to where the turret is already going
            targetDeg = autoAim ? chooseWrapped(desired, targetDeg) : 0;
            // 3. Ticks, kept inside the AIM limits (inside the hard stops). NOT rounded: the controller gets the exact
            //    target (a whole tick is 0.9 deg).
            double rawTicks = targetDeg / 360.0 * TurretConstants.TICKS_PER_TURRET_REV;
            double targetTicksExact = TurretFixPidf.clipTarget(rawTicks);
            targetTicks = (int) Math.round(targetTicksExact);
            // 4. Feedforward: how fast the target is moving (ticks/s), worked out from the robot's motion instead of
            //    by differentiating the target (a Kalman correction would otherwise look like a burst of speed).
            double rateTps = autoAim && targetTicksExact == rawTicks
                    ? aimRateDps(pose, vel) / 360.0 * TurretConstants.TICKS_PER_TURRET_REV : 0;
            int now = turret.getCurrentPosition();
            double power = USE_PIDF
                    ? pid.update(targetTicksExact, now, turret.getVelocity(), rateTps) // boundaries applied inside
                    : respectBoundaries(fixedPower(targetTicks - now), now);
            turret.setPower(power);
            lastPower = power;
            launcher.setMotorRPM(LAUNCHER_RPM); // custom controller: must be called every loop

            telemetry.addData("Auto aim (A)", autoAim ? "ON - pointing at the red HIVE" : "OFF - going to 0");
            telemetry.addData("Target cell", "%s (tags %s) - robot is on the %s side of Y = 72",
                    redWallSide ? "RED WALL" : "AUDIENCE", redWallSide ? "30-33" : "34-37",
                    redWallSide ? "red wall / far" : "audience");
            telemetry.addData("Turret control", USE_PIDF ? "PIDF  " + pid.terms()
                    : String.format(java.util.Locale.US, "FIXED %.2f power (no PID)", TURRET_POWER));
            telemetry.addData("Pose (B = reset)", "(%.1f, %.1f) %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Launcher", "%.0f / %.0f RPM  %s", launcher.getRPM(), LAUNCHER_RPM,
                    launcher.isBoosting() ? "BOOST" : "");
            telemetry.addData("Limelight", visionStatus);
            Pose raw = pinpoint.pose();
            telemetry.addData("Kalman vs raw Pinpoint", "%+.1f, %+.1f in", pose.x() - raw.x(), pose.y() - raw.y());
            telemetry.addData("Aim point", "(%.1f, %.1f), %.1f in away, %+.1f° from robot front", targetX, targetY,
                    Math.hypot(targetX - pose.x(), targetY - pose.y()), desired);
            telemetry.addData("Turret target", "%+.2f°  = %+.2f ticks, moving %+.0f ticks/s", targetDeg, targetTicksExact, rateTps);
            telemetry.addData("Turret now", "%+d ticks (%+.1f°)  off by %+d ticks  power %.2f%s", now,
                    TurretConstants.ticksToDeg(now), targetTicks - now, lastPower,
                    !moving ? "  (there)" : edgeSlowed ? "  (SLOWED near a stop)" : edgeBlocked ? "  (BLOCKED at a stop)" : "");
            telemetry.addData("Limits", "aim %+.0f .. %+.0f°, hard stops %+d .. %+d ticks",
                    TurretConstants.MIN_DEG, TurretConstants.MAX_DEG,
                    degToTicks(TurretConstants.HARD_MIN_DEG), degToTicks(TurretConstants.HARD_MAX_DEG));
            telemetry.update();
        }
        turret.setPower(0);
        launcher.stopMotors();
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
     * How fast the turret angle that points at the HIVE is changing, deg/s (robot-relative, + = counter-clockwise):
     * the direction from the turret to the target turns as the turret moves, minus the robot's own turning.
     */
    private double aimRateDps(Pose p, Velocity v) {
        double h = p.heading(), c = Math.cos(h), s = Math.sin(h);
        double ox = TurretConstants.TURRET_FORWARD_IN * c - TurretConstants.TURRET_LEFT_IN * s;
        double oy = TurretConstants.TURRET_FORWARD_IN * s + TurretConstants.TURRET_LEFT_IN * c;
        double pvx = v.vx - v.omega * oy, pvy = v.vy + v.omega * ox; // turret pivot velocity, field frame
        double dx = targetX - (p.x() + ox), dy = targetY - (p.y() + oy);
        double r2 = dx * dx + dy * dy;
        if (r2 < 1) return 0;
        return Math.toDegrees((dy * pvx - dx * pvy) / r2 - v.omega);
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
