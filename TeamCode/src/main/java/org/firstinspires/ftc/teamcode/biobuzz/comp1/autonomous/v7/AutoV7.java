package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v7;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.FlywheelSpeedTable;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.advanced.Flywheel;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.pedro.Constants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.AryanAxonTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.RedHiveGoal;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.Hive;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.TagObservation;


/**
 * Auto V7 (RED). Paths in PathsV7. Changes from V6:
 *   - Tip wait works from the AUDIENCE side: before the tip the red tags face the audience (that's why V5, starting at
 *     the far wall, waited for them to APPEAR). From here we see them first, then wait for them to DISAPPEAR.
 *     Gives up after TIP_TIMEOUT_SEC so the robot never sits out the whole auto.
 *   - No path 4 / shot 4 (shot 3 already fires while intaking at the FLOWER). Saves ~4 s.
 *   - Path 3 is full speed to just in front of the FLOWER, then a short slow straight drive in (like V5).
 *   - Path 7 stops in front of the FLOWER (47, 118) instead of ramming it; the last shot and park go from there.
 *   - Park is a straight line from there (the V5 park curve dipped to y ~66 and back).
 *   - FLOWER aim offset -10 (V5's value from the same spot).
 *   - No exact 180 deg turns (paths 1 and 2 use 269 / 91).
 */
@Autonomous(name = "BioBuzz Auto V7", group = "BioBuzz")
public class AutoV7 extends LinearOpMode {

    // ======================= TIMING (tune) =======================
    /** Wait this long for the HIVE to tip, then go anyway. TUNE to how long the tip really takes. */
    private static final double TIP_TIMEOUT_SEC = 3.0;
    /** Red tags seen this many loops in a row = we are looking at the HIVE (before the tip). */
    private static final int RED_TAG_CONFIRM_FRAMES = 5;
    /** ...then gone this many loops in a row = it tipped (the tags now face the far wall). */
    private static final int RED_TAG_GONE_FRAMES = 10;
    /** Before feeding: wait (up to this) for the launcher to be at speed and the turret on target. */
    private static final double READY_TIMEOUT_SEC = 0.6; // was 1.0
    /** How long the transfer feeds per shot (long enough for all 4 balls). */
    private static final double SHOOT_SEC = 1.6; // was 2.0
    /** Parked at a FLOWER pulling balls out. */
    private static final double FLOWER_INTAKE_SEC = 1.2; // was 1.5
    /** First FLOWER: intake + feed the launcher together for FLOWER_INTAKE_SEC + this (to clear the last ball). */
    private static final double FLOWER_FEED_EXTRA_SEC = 0.7; // was 1.0
    /** Extra time sitting in the corner after path 4 to finish grabbing balls. */
    private static final double CORNER_INTAKE_SEC = 0.3; // was 0.5
    /** Speed for the straight drive into the far wall FLOWER, fraction of top speed (1.0 = full). */
    /** runPathUntilStalled: "stopped" = moved less than STALL_MOVE_IN for STALL_SEC (checked after STALL_MIN_SEC). */
    private static final double STALL_MOVE_IN = 0.3;
    private static final double STALL_SEC = 0.25;
    private static final double STALL_MIN_SEC = 0.5;
    private static final double INTO_FLOWER_SPEED = 0.4;
    /** Give up on a path after this long so a stuck robot still runs the rest of the auto. */
    private static final double PATH_TIMEOUT_SEC = 6.0;

    // ======================= MECHANISMS (same as the TeleOp) =======================
    private static final double INTAKE_POWER = 1.0;          // + = in
    private static final double TRANSFER_FEED_POWER = -0.8;  // - = up into the launcher
    /** Turret aim corrections from field testing, degrees (+ = further LEFT). */
    private static final double PRELOAD_AIM_OFFSET_DEG = 13.0;  // preload correction (20 was ~7 deg too far left)
    private static final double FLOWER1_AIM_OFFSET_DEG = -10.0; // V5's value from this same FLOWER spot (~10 deg too far left at 0)
    private static final double LAST_AIM_OFFSET_DEG = 10.0;     // last 4 shots (back at the shooting spot): ~10 deg too far right
    private static final double TRANSFER_DOWN_POWER = 0.5;   // down, away from the launcher, when not shooting
    private static final double RAMP_DOWN = 0.380;
    private static final double RAMP_UP = 1.0;   // same as the TeleOp
    /** Ready to feed when the launcher is within this of its target and the turret within TURRET_READY_DEG. */
    private static final double AT_SPEED_FRACTION = 0.03;
    private static final double TURRET_READY_DEG = 1.0; // was 3 - wait for a tight aim before feeding

    private Follower follower;
    private AryanAxonTurret turret;
    private Flywheel launcher;
    private DcMotor intake, transfer;
    private Servo flowerServo;
    private Limelight3A limelight;
    private RedHiveGoal goal;

    private boolean intakeOn = true;
    private boolean feeding = false;
    private boolean mechanismsOn = false;
    /** Added to the turret aim while it is set (degrees, + = left). */
    private double aimOffsetDeg = 0;
    /** Final path: hold the turret at 0 (front) for TeleOp instead of aiming. */
    private boolean turretToFront = false;
    /** Every launch speed in this Auto times this. 0.95 = 5% slower than the speed table (was 0.91, raised a bit after field testing). */
    private static final double LAUNCH_SCALE = 1.0; // same as V5: 100% of FlywheelSpeedTable
    private double launchTps = LAUNCH_SCALE * FlywheelSpeedTable.DEFAULT_TPS;
    /**
     * LONG RANGE (same as V5 / Aryan's TeleOp): past LONG_RANGE_IN the wheel dips more per ball, so there the launcher uses
     * at least LONG_RANGE_KP, LONG_RANGE_SPEED_SCALE on the table speed, and a stronger dip boost.
     * Back to normal below LONG_RANGE_IN - LONG_RANGE_HYSTERESIS_IN.
     */
    private static final double LONG_RANGE_IN = 60.0, LONG_RANGE_HYSTERESIS_IN = 3.0;
    private static final double LONG_RANGE_KP = 0.0050;
    private static final double LONG_RANGE_SPEED_SCALE = 1.03;
    private static final double LONG_RANGE_BOOST_BELOW = 0.03, LONG_RANGE_BOOST_EXIT = 0.008;
    private static final double NORMAL_BOOST_BELOW = 0.05, NORMAL_BOOST_EXIT = 0.015; // Flywheel's own defaults
    private boolean longRange = false;
    /** Flywheel.KP when this Auto started: used outside long range. */
    private double normalKp;
    /** Once set (after shot 9), the launcher holds this speed instead of following distance (NaN = follow distance). */
    private double lockedTps = Double.NaN;
    /** Pause before the last 4 shots so the robot and launcher settle. */
    private static final double LAST_SHOT_PAUSE_SEC = 0.25;
    private double turretTarget = Double.NaN;
    private String step = "init";
    /** How the tip wait ended (shown all auto). */
    private String tipNote = "-";

    @Override
    public void runOpMode() {
        normalKp = Flywheel.KP;
        turret = new AryanAxonTurret(hardwareMap); // Axon servo turret: zeroed during INIT, must face FRONT
        follower = Constants.create(hardwareMap);
        follower.setPose(PathsV7.start);
        goal = new RedHiveGoal(PathsV7.start.y());

        launcher = new Flywheel();
        launcher.init(hardwareMap);
        intake = hardwareMap.dcMotor.get("intakeMotor");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer = hardwareMap.dcMotor.get("transferMotor");
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        flowerServo = hardwareMap.get(Servo.class, "flowerServo"); // not moved until START

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(HiveTagGeometry.APRILTAG_PIPELINE);
        limelight.start();

        // Build the paths during INIT so START is instant
        PathsV7 paths = new PathsV7();
        Path path1 = paths.path1(), path2 = paths.path2(), path3 = paths.path3(), intoFlower = paths.intoFlower(),
                path5 = paths.path5(), path6 = paths.path6(), path7 = paths.path7(), park = paths.park();

        // INIT: odometry only (nothing moves). Check the start pose on telemetry.
        while (opModeInInit()) {
            follower.update();
            turret.update(); // wakes the Axon and takes "front" once its reading is steady
            Pose p = follower.pose();
            telemetry.addLine("Auto V7 ready. Turret facing robot FRONT? 4 preloads in?");
            telemetry.addData("TURRET ZERO", turret.zeroStatus());
            telemetry.addData("Turret", "%+.1f°  (%.3f V)", turret.angleDeg(), turret.volts());
            telemetry.addData("Pose", "(%.1f, %.1f) %.1f°  (should be 53.0, 8.0, 90)",
                    p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.update();
        }
        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        // START: everything on
        mechanismsOn = true;
        flowerServo.setPosition(RAMP_UP);   // ramp UP except while intaking from a FLOWER (same as the TeleOp)
        intakeOn = true;

        // 1. Wait for the red HIVE to tip, then shoot the preloads from the start
        waitForRedHive();
        limelight.stop();
        aimOffsetDeg = PRELOAD_AIM_OFFSET_DEG;
        shoot("1. Shooting preloads");
        aimOffsetDeg = 0;

        // 2. Path 1 -> audience corner (ends against the walls: stop pushing once stalled), pick up floor balls
        runPathUntilStalled(path1, "2. Path 1 -> audience corner");
        holdFor(FLOWER_INTAKE_SEC, "2. Intaking in the corner");

        // 3. Path 2 -> GARDEN shooting spot (64, 132), shoot
        runPath(path2, "3. Path 2 -> GARDEN shooting spot");
        aimOffsetDeg = PRELOAD_AIM_OFFSET_DEG;
        shoot("3. Shooting at GARDEN spot");
        aimOffsetDeg = 0;

        // 4. Path 3 (full speed) -> in front of the FLOWER, then slowly straight INTO it (stop pushing once touching),
        //    then intake AND shoot together (balls go straight through to the launcher)
        runPath(path3, "4. Path 3 -> in front of the FLOWER");
        flowerServo.setPosition(RAMP_DOWN);                              // FLOWER ramp DOWN to pull balls out
        runPathUntilStalled(intoFlower, "4. Into the FLOWER (slow)", INTO_FLOWER_SPEED);
        aimOffsetDeg = FLOWER1_AIM_OFFSET_DEG;
        intakeWhileShooting(FLOWER_INTAKE_SEC + FLOWER_FEED_EXTRA_SEC, "4. Intaking + shooting at FLOWER");
        aimOffsetDeg = 0;
        flowerServo.setPosition(RAMP_UP);

        // 5. Path 5 -> corner, then path 6 straight into the wall FLOWER (stop pushing once stalled), intake there
        runPath(path5, "5. Path 5 -> corner (intaking)");
        flowerServo.setPosition(RAMP_DOWN);                              // FLOWER ramp DOWN to pull balls out
        runPathUntilStalled(path6, "5. Path 6 -> into the wall FLOWER");
        holdFor(FLOWER_INTAKE_SEC, "5. Intaking from wall FLOWER");
        flowerServo.setPosition(RAMP_UP);

        // 6. Path 7 -> in front of the FLOWER (47, 118), shoot the last balls
        aimOffsetDeg = LAST_AIM_OFFSET_DEG;                              // already aimed by the time it arrives
        runPath(path7, "6. Path 7 -> last shooting spot");
        holdFor(LAST_SHOT_PAUSE_SEC, "6. Settling before the last shots");
        shoot("6. Last shots");
        aimOffsetDeg = 0;

        // 7. Park: intake off, turret to 0 (front) for TeleOp
        intakeOn = false;
        turretToFront = true;
        runPath(park, "7. Park");

        // Done: hold the park spot, everything else off
        mechanismsOn = false;
        step = "Done - parked";
        while (opModeIsActive()) {
            updateRobot();
            telemetry.update();
        }
        stopAll();
    }

    // ======================= STEPS =======================

    /**
     * From the AUDIENCE side the red tags face us until the HIVE tips (V5 started at the far wall, where it was the
     * other way round). So: first see red tags RED_TAG_CONFIRM_FRAMES loops in a row (we are looking at the HIVE),
     * then wait until they are gone RED_TAG_GONE_FRAMES loops in a row (it tipped). Never seeing them at all, or the
     * tip taking longer than TIP_TIMEOUT_SEC, just goes on (and says so on telemetry).
     */
    private void waitForRedHive() {
        ElapsedTime timer = new ElapsedTime();
        int seen = 0, gone = 0;
        boolean watching = false;
        while (opModeIsActive() && timer.seconds() < TIP_TIMEOUT_SEC) {
            boolean red = seesRedTag();
            if (!watching) {
                seen = red ? seen + 1 : 0;
                if (seen >= RED_TAG_CONFIRM_FRAMES) watching = true;
            } else {
                gone = red ? 0 : gone + 1;
                if (gone >= RED_TAG_GONE_FRAMES) break; // tipped
            }
            step = watching
                    ? String.format("1. HIVE seen, waiting for it to tip (%.1f s, gone %d/%d)",
                            timer.seconds(), gone, RED_TAG_GONE_FRAMES)
                    : String.format("1. Looking for red HIVE tags (%.1f s, %d/%d)",
                            timer.seconds(), seen, RED_TAG_CONFIRM_FRAMES);
            updateRobot();
            telemetry.update();
        }
        if (timer.seconds() >= TIP_TIMEOUT_SEC) {
            tipNote = watching ? "TIMED OUT (HIVE seen, never tipped)" : "TIMED OUT (never saw red tags)";
        } else {
            tipNote = String.format("tipped at %.1f s", timer.seconds());
        }
    }

    private boolean seesRedTag() {
        for (TagObservation tag : HiveTagGeometry.readTags(limelight.getLatestResult())) {
            if (tag.info.hive == Hive.RED) return true;
        }
        return false;
    }

    /** Wait (briefly) until the launcher is at speed and the turret is on target, then feed for SHOOT_SEC. */
    private void shoot(String status) {
        ElapsedTime timer = new ElapsedTime();
        step = status + " (getting ready)";
        while (opModeIsActive() && timer.seconds() < READY_TIMEOUT_SEC && !readyToShoot()) {
            updateRobot();
            telemetry.update();
        }
        feeding = true;
        step = status;
        timer.reset();
        while (opModeIsActive() && timer.seconds() < SHOOT_SEC) {
            updateRobot();
            telemetry.update();
        }
        feeding = false;
    }

    private boolean readyToShoot() {
        boolean atSpeed = launcher.getTicksPerSec() >= launchTps * (1 - AT_SPEED_FRACTION);
        boolean aimed = !Double.isNaN(turretTarget) && Math.abs(turretTarget - turret.angleDeg()) <= TURRET_READY_DEG;
        return atSpeed && aimed;
    }

    private void runPath(Path path, String status) {
        runPath(path, status, 1.0);
    }

    /** speedFraction: 0..1 of top speed for just this path (Foresight's maxPathSpeed), restored afterwards. */
    private void runPath(Path path, String status, double speedFraction) {
        step = status;
        Constants.foresightConfig.maxPathSpeed.set(speedFraction >= 1.0 ? ForesightConfig.Constraint.NONE : speedFraction);
        try {
            follower.follow(path);
            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && follower.isBusy() && timer.seconds() < PATH_TIMEOUT_SEC) {
                updateRobot();
                telemetry.update();
            }
        } finally {
            Constants.foresightConfig.maxPathSpeed.set(ForesightConfig.Constraint.NONE);
        }
    }

    /**
     * Like runPath, but for driving INTO something: ends once the robot has barely moved for STALL_SEC (it's up
     * against it), then holds where it actually is instead of where the path said, so it stops pushing.
     */
    private void runPathUntilStalled(Path path, String status) {
        runPathUntilStalled(path, status, 1.0);
    }

    private void runPathUntilStalled(Path path, String status, double speedFraction) {
        step = status;
        Constants.foresightConfig.maxPathSpeed.set(speedFraction >= 1.0 ? ForesightConfig.Constraint.NONE : speedFraction);
        try {
            follower.follow(path);
            ElapsedTime timer = new ElapsedTime();
            ElapsedTime stillTimer = new ElapsedTime();
            Pose last = follower.pose();
            while (opModeIsActive() && follower.isBusy() && timer.seconds() < PATH_TIMEOUT_SEC) {
                updateRobot();
                telemetry.update();
                Pose now = follower.pose();
                if (Math.hypot(now.x() - last.x(), now.y() - last.y()) > STALL_MOVE_IN) {
                    last = now;
                    stillTimer.reset();
                } else if (timer.seconds() > STALL_MIN_SEC && stillTimer.seconds() > STALL_SEC) {
                    break; // up against the FLOWER
                }
            }
        } finally {
            Constants.foresightConfig.maxPathSpeed.set(ForesightConfig.Constraint.NONE);
        }
        follower.hold(follower.pose()); // hold where it stopped - no pushing
    }

    /**
     * Intake AND shoot at the same time: wait (briefly) for the launcher / turret like shoot(), then feed the launcher
     * for `seconds` while the intake keeps pulling balls in - balls go straight through, no waiting for all 4.
     */
    private void intakeWhileShooting(double seconds, String status) {
        ElapsedTime timer = new ElapsedTime();
        step = status + " (getting ready)";
        while (opModeIsActive() && timer.seconds() < READY_TIMEOUT_SEC && !readyToShoot()) {
            updateRobot();
            telemetry.update();
        }
        feeding = true;
        step = status;
        timer.reset();
        while (opModeIsActive() && timer.seconds() < seconds) {
            updateRobot();
            telemetry.update();
        }
        feeding = false;
    }

    /** Holds the end of the last path (the follower keeps holding) while everything keeps running. */
    private void holdFor(double seconds, String status) {
        step = status;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            updateRobot();
            telemetry.update();
        }
    }

    // ======================= EVERY LOOP =======================

    /** Drive, aim the turret, run the launcher / intake / transfer. Call once per loop. */
    private void updateRobot() {
        follower.update();
        turret.update(); // Axon encoder
        Pose pose = follower.pose();
        turret.updateHeading(pose.heading());
        goal.update(pose.y());

        if (!mechanismsOn) {
            if (turretToFront) turret.holdDeg(0); // parked: keep the turret locked at front for TeleOp
            else turret.stop();
            launcher.stopMotors();
            intake.setPower(0);
            transfer.setPower(0);
            addTelemetry(pose);
            return;
        }

        turretTarget = turretToFront ? turret.holdDeg(0)
                : turret.aimAt(pose.x(), pose.y(), pose.heading(), goal.x(), goal.y(), aimOffsetDeg);

        // Launcher speed from the turret-to-cell distance (same table as the TeleOp)
        double h = pose.heading();
        double tx = pose.x() + TurretConstants.TURRET_FORWARD_IN * Math.cos(h) - TurretConstants.TURRET_LEFT_IN * Math.sin(h);
        double ty = pose.y() + TurretConstants.TURRET_FORWARD_IN * Math.sin(h) + TurretConstants.TURRET_LEFT_IN * Math.cos(h);
        double distance = Math.hypot(goal.x() - tx, goal.y() - ty);
        if (!longRange && distance > LONG_RANGE_IN) longRange = true;
        else if (longRange && distance < LONG_RANGE_IN - LONG_RANGE_HYSTERESIS_IN) longRange = false;
        Flywheel.KP = longRange ? Math.max(LONG_RANGE_KP, normalKp) : normalKp;
        Flywheel.BOOST_BELOW_FRACTION = longRange ? LONG_RANGE_BOOST_BELOW : NORMAL_BOOST_BELOW;
        Flywheel.BOOST_EXIT_FRACTION = longRange ? LONG_RANGE_BOOST_EXIT : NORMAL_BOOST_EXIT;
        launchTps = !Double.isNaN(lockedTps) ? lockedTps
                : LAUNCH_SCALE * (longRange ? LONG_RANGE_SPEED_SCALE : 1.0) * FlywheelSpeedTable.velocityFor(distance);
        launcher.setMotorRPM(Flywheel.ticksPerSecToRpm(launchTps)); // must run every loop

        intake.setPower(intakeOn ? INTAKE_POWER : 0);
        transfer.setPower(feeding ? TRANSFER_FEED_POWER : TRANSFER_DOWN_POWER);
        addTelemetry(pose);
    }

    private void stopAll() {
        turret.stop();
        launcher.stopMotors();
        // Flywheel's settings are static: put them back so TeleOp doesn't start with the long-range ones
        Flywheel.KP = normalKp;
        Flywheel.BOOST_BELOW_FRACTION = NORMAL_BOOST_BELOW;
        Flywheel.BOOST_EXIT_FRACTION = NORMAL_BOOST_EXIT;
        intake.setPower(0);
        transfer.setPower(0);
        limelight.stop();
    }

    private void addTelemetry(Pose pose) {
        telemetry.addData("Step", step);
        telemetry.addData("HIVE tip", tipNote);
        telemetry.addData("Pose", "(%.1f, %.1f) %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Aiming at", "%s cell (%.1f, %.1f)", goal.aimingTop() ? "TOP" : "BOTTOM", goal.x(), goal.y());
        telemetry.addData("Turret", "%.1f° -> %s", turret.angleDeg(),
                Double.isNaN(turretTarget) ? "-" : String.format("%.1f°", turretTarget));
        telemetry.addData("Launcher", "%.0f / %.0f ticks/s%s%s", launcher.getTicksPerSec(), launchTps,
                launcher.isBoosting() ? "  BOOST" : "", longRange ? "  LONG RANGE" : "");
        telemetry.addData("Intake / transfer", "%s / %s", intakeOn ? "IN" : "off", feeding ? "FEEDING" : "down");
    }
}
