package org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.FusionLocalizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.pedro.Constants;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;

/**
 * Pinpoint + Limelight pose for the turretFix OpModes.
 *
 * The Pinpoint drives the pose. Pedro's FusionLocalizer (a Kalman filter that keeps a short pose history) blends
 * in Limelight X/Y. Each Limelight frame is stamped with the moment the picture was TAKEN, so the filter compares
 * it with where the robot WAS then and carries the correction forward to now.
 * HEADING IS NEVER MEASURED: the Pinpoint gyro is trusted, so no Limelight frame can rotate the robot.
 *
 * A frame is used only if ALL of these hold (otherwise it is skipped; status() says why):
 *   1. fresh, a NEW camera frame (de-duplicated by the Limelight's own timestamp), capture time inside the history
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
 *     tag height changes about 12 in per radian of tilt, so the tilt is only good to about +/-5 deg.
 *   - A moving HIVE swings at well over 100 deg/s: the tags move about 1 in during one exposure (blur), so the tag
 *     corners themselves are wrong.
 *   - It lasts well under a second, and the Pinpoint is accurate over that time. Skipping it loses nothing.
 *   - The HIVE also bounces when it lands, hence SETTLE_SEC of steady resting frames before anything is used.
 */
public class TurretFixVision {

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

    public final PinpointLocalizer pinpoint;
    public final FusionLocalizer fusion;
    private final Limelight3A limelight;
    /** Limelight corrections on / off (the Pinpoint keeps running either way). */
    public boolean on = true;

    private final ElapsedTime clock = new ElapsedTime();
    /** Own copy of recent fused poses {nanoTime, x, y, heading} to look up "where was the robot at capture time". */
    private final ArrayDeque<double[]> poseHistory = new ArrayDeque<>();
    private final ArrayDeque<double[]> outliers = new ArrayDeque<>(); // {t, dx, dy}
    private double[][] restTable = null;
    private double restSince = 0, lastTagsSeen = -1e9, lastMeasTime = -1e9;
    private double lastFrameTs = Double.NaN;
    private int measurements = 0, rejectedOutlier = 0, relocations = 0, duplicates = 0;
    private String status = "waiting";

    /**
     * Sets every hub to AUTO bulk caching (create a BulkReader AFTER this), builds the Pinpoint + Kalman filter and
     * starts the Limelight on the AprilTag pipeline. Keep the robot still: the Pinpoint calibrates here.
     */
    public TurretFixVision(HardwareMap hw) {
        for (LynxModule hub : hw.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        pinpoint = new PinpointLocalizer(hw, Constants.localizerConfig);
        fusion = new FusionLocalizer(pinpoint,
                new Pose(START_VAR_IN2, START_VAR_IN2, START_VAR_RAD2),
                new Pose(DRIFT_VAR_PER_IN, DRIFT_VAR_PER_IN, DRIFT_VAR_PER_RAD),
                new Pose(1, 1, 1), // default measurement variance (every measurement passes its own)
                HISTORY_SIZE);
        limelight = hw.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(TurretFixField.APRILTAG_PIPELINE);
        limelight.start();
    }

    /** A Pedro follower using this Kalman-filtered pose (same drivetrain and Foresight as Constants.create). */
    public Follower createFollower(HardwareMap hw) {
        return new Follower(fusion, new Mecanum(hw, Constants.drivetrainConfig), new Foresight(Constants.foresightConfig));
    }

    /** Raw Pinpoint pose (what the pose would be with no Limelight). */
    public Pose rawPinpoint() {
        return pinpoint.pose();
    }

    public String status() {
        return status;
    }

    /** Call after follower.setPose(...) (old history no longer matches). */
    public void poseWasSet() {
        poseHistory.clear();
        outliers.clear();
    }

    public void stop() {
        limelight.stop();
    }

    /** The Limelight, for OpModes that also read the tags directly (e.g. distance to the HIVE). */
    public Limelight3A limelight() {
        return limelight;
    }

    /** Call every loop: after follower.update(), then before using follower.pose(). */
    public void update(Follower follower) {
        recordPose(follower.pose());
        readLimelight(follower);
    }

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

    private void readLimelight(Follower follower) {
        double now = clock.seconds();
        String tally = String.format(java.util.Locale.US, "  [%d used, %d outliers, %d relocations, %d repeats]",
                measurements, rejectedOutlier, relocations, duplicates);
        if (!on) {
            status = "OFF";
            return;
        }
        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid() || r.getStaleness() > MAX_STALENESS_MS) {
            status = "no fresh frame" + tally;
            return;
        }
        // DE-DUPLICATION: the SDK fetches results ~100x/s and stamps each FETCH with the hub clock, so the same camera
        // frame can arrive several times. The Limelight's own frame timestamp ("ts") only changes with a new picture.
        // Only the first fetch of a frame is used (its staleness is the smallest, so its capture time is the best).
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
            if (p.z <= 0) continue; // no 3D solve (Full 3D off?)
            double[] c = TurretFixField.cameraToRobot(p.x, p.y, p.z);
            ids.add(id);
            rob.add(new double[]{c[0], c[1], c[2], range});
        }
        if (ids.isEmpty()) {
            status = "no red HIVE tags" + tally;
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
            status = String.format(java.util.Locale.US, "HIVE moving (heights off %.1f in) - skipped", heightErr) + tally;
            return;
        }
        if (table != restTable) {
            restTable = table;
            restSince = now;
        }
        if (now - restSince < SETTLE_SEC) {
            status = "HIVE settling (" + TurretFixField.tableName(table) + ")" + tally;
            return;
        }

        // ---- 2. robot motion ----
        Velocity vel = follower.velocity();
        double speed = Math.hypot(vel.vx, vel.vy), turnDps = Math.toDegrees(Math.abs(vel.omega));
        if (turnDps > MAX_TURN_DPS || speed > MAX_SPEED_IPS) {
            status = String.format(java.util.Locale.US, "moving too fast (%.0f in/s, %.0f deg/s)", speed, turnDps) + tally;
            return;
        }
        if (now - lastMeasTime < MEAS_PERIOD_SEC) return;

        // ---- 1. where the filter thinks the robot was when the picture was taken ----
        double[] past = poseAt(captureNanos);
        if (past == null) {
            status = String.format(java.util.Locale.US, "frame older than the history (%.0f ms)", delayMs) + tally;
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
            status = est.size() + " usable tags (need " + MIN_TAGS + ", within " + (int) MAX_RANGE_IN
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
            status = String.format(java.util.Locale.US, "tags disagree by %.1f in - skipped", spread) + tally;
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
                    poseWasSet();
                    relocations++;
                    status = String.format(java.util.Locale.US, "RELOCATED by (%+.1f, %+.1f) in", ax, ay) + tally;
                    return;
                }
            }
            status = String.format(java.util.Locale.US, "outlier: %.1f in from the filter - skipped", innov) + tally;
            return;
        }
        outliers.clear();

        // ---- measurement variance: range, tag count, spread, motion during the timestamp uncertainty ----
        double sigma = SIGMA_AT_48_IN * (mr / 48.0) * (mr / 48.0) / Math.sqrt(est.size());
        double motion = TIME_SIGMA_SEC * (speed + mr * Math.abs(vel.omega));
        double var = sigma * sigma + motion * motion + spread * spread / 4 + 0.01;
        fusion.addMeasurement(new Pose(mx, my, Double.NaN), captureNanos, new Pose(var, var, 1.0));
        lastMeasTime = now;
        measurements++;
        status = String.format(java.util.Locale.US, "USED %d tags, %.1f in off, +/-%.2f in, %.0f ms old",
                est.size(), innov, Math.sqrt(var), delayMs) + tally;
    }
}
