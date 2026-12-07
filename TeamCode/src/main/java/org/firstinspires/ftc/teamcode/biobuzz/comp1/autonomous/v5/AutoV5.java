package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v5;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.api.PoseFactory;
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
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.RedHiveGoal;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.AryanAxonTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretDrive;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.FixedTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.Hive;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.TagObservation;

/**
 * Auto V5 (RED), the full auto: paths from "yeehw.pp (2).json" (PathsV5) with intake, transfer, launcher and turret.
 *
 * The whole time: intake ON, flower ramp DOWN, launcher spinning at the speed for the current distance (same table as
 * the TeleOp), turret aiming at the red HIVE cell on the robot's half of the field (odometry).
 *
 *   1. Ramp down, wait for the red HIVE to tip (Limelight sees a red tag)
 *   2. Shoot the 4 preloads from the start spot (at least 2.5 s after START)
 *   3. Path 1 -> lined up in front of the far wall FLOWER, then straight INTO the FLOWER (slower)
 *   4+5. Intake from the FLOWER while SHOOTING (the transfer feeds the launcher the whole time, it does not wait
 *        for all 4 balls)
 *   6. Path 2 -> red wall FLOWER
 *   7. Intake from that FLOWER
 *   8. Path 3 -> shooting spot
 *   9. Shoot
 *  10. Path 4 -> corner, intaking on the way (+ a short hold in the corner)
 *  11. Path 5 -> back to the shooting spot (path 3 end), aiming on the way
 *  12. Pause 0.25 s, shoot from there
 *  13. Park path, turret locked at 0 for TeleOp (the intake stays on at full power the whole match)
 *
 * BEFORE PRESSING INIT
 *   1. Robot at PathsV5.start (29.0, 133.7) facing the audience (heading 270), STILL while the Pinpoint calibrates.
 *   2. TURRET POINTING STRAIGHT OUT THE ROBOT FRONT: the Axon servo turret (AryanAxonTurret, same as Aryan's TeleOp
 *      Red) takes "front" at INIT once the Axon is awake - wait for "TURRET ZERO: zeroed" on telemetry.
 *   3. 4 preloads loaded. Nothing moves until START.
 */
@Autonomous(name = "!!! DCI2 AUTO FAR RED", group = "BioBuzz")
public class AutoV5 extends LinearOpMode {

    /** BLUE subclasses return true: every AprilTag is read as its 180 deg rotated twin (HiveTagGeometry.rotatedTagId). */
    protected boolean blueAlliance() {
        return false;
    }

    /** The "NO BATT COMP" subclasses return false: the launcher gets no battery-voltage compensation. */
    protected boolean launcherVoltageCompensation() {
        return true;
    }

    // ======================= TIMING (tune) =======================
    /** Wait this long for the HIVE to tip, then go anyway. POSITIVE_INFINITY = wait as long as it takes. */
    private static final double TIP_TIMEOUT_SEC = Double.POSITIVE_INFINITY;
    private static final int RED_TAG_CONFIRM_FRAMES = 5;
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
    /** Path 4 (to the corner, intaking): slower so the robot doesn't knock the balls away (fraction of top speed). */
    private static final double CORNER_PATH_SPEED = 0.6;
    /** ...and slower again from ~(24.2, 6.0) on, through the corner balls. */
    private static final double CORNER_INTAKE_PATH_SPEED = 0.35;
    /** Give up on a path after this long so a stuck robot still runs the rest of the auto. */
    private static final double PATH_TIMEOUT_SEC = 6.0;

    // ======================= MECHANISMS (same as the TeleOp) =======================
    private static final double INTAKE_POWER = 1.0;          // + = in
    private static final double TRANSFER_FEED_POWER = -0.8;  // - = up into the launcher (same as AutoV6)
    private static final double PRELOAD_FEED_POWER = -0.75;  // preload shots only: a bit slower
    /** Transfer power while feeding right now (TRANSFER_FEED_POWER except for the preloads). */
    private double feedPower = TRANSFER_FEED_POWER;
    /** Turret aim corrections from field testing, degrees (+ = further LEFT). */
    private static final double PRELOAD_AIM_OFFSET_DEG = 11.0; // preloads, shot from the START spot again (11 = last tuned
                                                                // start-spot value; -7 was for the FLOWER 1 spot)
    private static final double FLOWER1_AIM_OFFSET_DEG = -10.0; // shooting while intaking at FLOWER 1: ~10 deg too far left
    private static final double LAST_AIM_OFFSET_DEG = 0.0;      // last 4 shots: +5 was ~5 deg too far left (+ = left)
    private static final double TRANSFER_DOWN_POWER = 0.5;   // down, away from the launcher, when not shooting
    private static final double RAMP_DOWN = 0.330;
    private static final double RAMP_UP = 0.935;   // same as the TeleOp
    /**
     * The ramp stays UP from START (so it can't hit the alliance partner) and drops when the robot gets within
     * RAMP_DROP_RADIUS_IN of this point on path 1, on the way to the first FLOWER (path 1 passes 2 in from it).
     */
    private static final double RAMP_DROP_X = 37.1, RAMP_DROP_Y = 117.5, RAMP_DROP_RADIUS_IN = 4.0;
    /** True while waiting to drop the ramp at RAMP_DROP_X / Y. */
    private boolean rampDropPending = false;
    /** Ready to feed when the launcher is within this of its target and the turret within TURRET_READY_DEG. */
    private static final double AT_SPEED_FRACTION = 0.03;
    private static final double TURRET_READY_DEG = 1.0; // was 3 - wait for a tight aim before feeding

    private Follower follower;
    private TurretDrive turret;
    private Flywheel launcher;
    private DcMotor intake, transfer;
    private Servo flowerServo;
    private Limelight3A limelight;
    private RedHiveGoal goal;

    private boolean intakeOn = true;
    /** START was pressed: from then on the intake runs at full power until the OpMode ends. */
    private boolean started = false;
    private boolean feeding = false;
    private boolean mechanismsOn = false;
    /** Added to the turret aim while it is set (degrees, + = left). */
    private double aimOffsetDeg = 0;
    /** Final path: hold the turret at 0 (front) for TeleOp instead of aiming. */
    private boolean turretToFront = false;
    /** Every launch speed in this Auto times this. 0.95 = 5% slower than the speed table (was 0.91, raised a bit after field testing). */
    private static final double LAUNCH_SCALE = 1.0; // 100% of FlywheelSpeedTable (measured speeds since 12/4; was 0.95)
    /** Extra launcher speed for EVERY shot (same as AutoV6: 1.02 = 2% faster). */
    private static final double LAUNCH_EXTRA_SCALE = 1.02;
    private double launchTps = LAUNCH_SCALE * LAUNCH_EXTRA_SCALE * FlywheelSpeedTable.DEFAULT_TPS;
    /**
     * LONG RANGE (same as Aryan's TeleOp): past LONG_RANGE_IN the wheel dips more per ball, so there the launcher uses at
     * least LONG_RANGE_KP, LONG_RANGE_SPEED_SCALE on the table speed, and a stronger dip boost (full power from 3% under
     * target until within 0.8%). Back to normal below LONG_RANGE_IN - LONG_RANGE_HYSTERESIS_IN.
     */
    private static final double LONG_RANGE_IN = 60.0, LONG_RANGE_HYSTERESIS_IN = 3.0;
    private static final double LONG_RANGE_KP = 0.0050;
    private static final double LONG_RANGE_SPEED_SCALE = 1.03; // same as AutoV6
    private static final double LONG_RANGE_BOOST_BELOW = 0.03, LONG_RANGE_BOOST_EXIT = 0.008;
    private static final double NORMAL_BOOST_BELOW = 0.05, NORMAL_BOOST_EXIT = 0.015; // Flywheel's own defaults
    private boolean longRange = false;
    /** Flywheel.KP when this Auto started: used outside long range. */
    private double normalKp;
    /** Flywheel.KP before this Auto changed it: put back at the end so TeleOp gets its own value. */
    private double teleOpKp;
    /** First two shooting spots (preloads + FLOWER 1): a touch faster, the 4th ball was hitting the rim. */
    // Per-shot launcher extras, same as AutoV6: only the preloads get one (+1%, on top of LAUNCH_EXTRA_SCALE)
    private static final double EARLY_SHOTS_SPEED_SCALE = 1.0;  // FLOWER 1 shots (was 1.05)
    private static final double PRELOAD_SPEED_SCALE = 1.01;     // preloads from the start (= AutoV6 PRELOAD_LAUNCH_EXTRA_SCALE)
    private static final double LAST_SHOTS_SPEED_SCALE = 1.0;   // last 4 (was 1.025)
    /** Extra speed multiplier while set (1.0 = none). */
    private double speedBoost = 1.0;
    /** Pause before the last 4 shots so the robot and launcher settle. */
    private static final double LAST_SHOT_PAUSE_SEC = 0.25;
    /** Pause before the preload shots (after path 1) so the robot and launcher settle. */
    private static final double PRELOAD_PAUSE_SEC = 0.5;
    /** The preloads are never shot sooner than this after START (launcher and turret ready, robot settled). */
    private static final double MIN_TIME_TO_FIRST_SHOT_SEC = 2.5;
    private double turretTarget = Double.NaN;
    private String step = "init";

    /** The turret this auto drives. Axon servo here; the MOTOR TURRET autos return a MotorTurret. */
    protected TurretDrive createTurret() {
        return new AryanAxonTurret(hardwareMap);
    }

    @Override
    public void runOpMode() {
        teleOpKp = Flywheel.KP;
        normalKp = Flywheel.KP; // same as AutoV6: the shared launcher kP (Flywheel.KP, 0.00082)
        turret = createTurret(); // zeroed during INIT, must face FRONT
        follower = Constants.create(hardwareMap);
        follower.setPose(PathsV5.start);
        goal = new RedHiveGoal(PathsV5.start.y());

        launcher = new Flywheel();
        launcher.init(hardwareMap);
        launcher.setVoltageCompensation(launcherVoltageCompensation());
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
        PathsV5 paths = new PathsV5();
        Path path1 = paths.path1(), intoFlower = paths.intoFlower(), path2 = paths.path2(), path3 = paths.path3(),
                path4Approach = paths.path4Approach(), path4Intake = paths.path4Intake(),
                path5 = paths.path5(), park = paths.park();

        // INIT: odometry only (nothing moves). Check the start pose on telemetry.
        while (opModeInInit()) {
            follower.update();
            turret.update(); // wakes the Axon and takes "front" once its reading is steady
            Pose p = follower.pose();
            telemetry.addLine("Auto V5 ready. Turret facing robot FRONT? 4 preloads in?");
            telemetry.addData("TURRET ZERO", turret.zeroStatus());
            telemetry.addData("Turret", "%+.1f°  (%s)", turret.angleDeg(), turret.encoderText());
            telemetry.addData("Pose", "(%.1f, %.1f) %.1f°  (should be 29.0, 133.7, 270)",
                    p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.update();
        }
        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        // START: everything on
        mechanismsOn = true;
        started = true;
        ElapsedTime sinceStart = new ElapsedTime();
        speedBoost = PRELOAD_SPEED_SCALE;                                // preloads +1% (spins up to it from START, as AutoV6)
        flowerServo.setPosition(RAMP_UP);                                // 1. ramp UP (clear of the alliance partner)
        intakeOn = true;

        waitForRedHive();                                                // 1. wait for the tip
        limelight.stop();

        // 2. Shoot the preloads from the START spot, but never sooner than MIN_TIME_TO_FIRST_SHOT_SEC after START
        aimOffsetDeg = PRELOAD_AIM_OFFSET_DEG;
        holdFor(Math.max(PRELOAD_PAUSE_SEC, MIN_TIME_TO_FIRST_SHOT_SEC - sinceStart.seconds()),
                "2. Spinning up / aiming before the preloads");
        feedPower = PRELOAD_FEED_POWER;
        shoot("2. Shooting preloads from the start");                    // 2.
        feedPower = TRANSFER_FEED_POWER;
        speedBoost = 1.0;
        aimOffsetDeg = 0;

        speedBoost = EARLY_SHOTS_SPEED_SCALE;                            // FLOWER 1 shots (1.0 = AutoV6 speeds)
        rampDropPending = true;                                          // ramp drops on path 1 at (37.1, 117.5)
        runPath(path1, "3. Path 1 -> in front of far wall FLOWER");       // 3.
        if (rampDropPending) {                                           // never got close enough: drop it now
            rampDropPending = false;
            flowerServo.setPosition(RAMP_DOWN);
        }

        // The end of this path is ~2 in INSIDE the FLOWER, so the robot can never reach it. Stop as soon as the robot
        // stops moving (it's touching the FLOWER) and hold THAT spot - otherwise the follower keeps ramming forward
        // the whole time it intakes and shoots (the "pow pow pow"), which also drags the battery and launcher down.
        runPathUntilStalled(intoFlower, "3. Into the FLOWER (slow)", INTO_FLOWER_SPEED);
        aimOffsetDeg = FLOWER1_AIM_OFFSET_DEG;
        intakeWhileShooting(FLOWER_INTAKE_SEC + FLOWER_FEED_EXTRA_SEC, "4+5. Intaking + shooting at FLOWER");
        aimOffsetDeg = 0;
        speedBoost = 1.0;                                                // back to normal for the rest

        // Ends 1 in further into the FLOWER; if it is already up against it, stop pushing there (no 6 s timeout)
        runPathUntilStalled(path2, "6. Path 2 -> red wall FLOWER", 1.0); // 6.
        holdFor(FLOWER_INTAKE_SEC, "7. Intaking from FLOWER");           // 7.
        runPath(path3, "8. Path 3 -> shooting spot");                    // 8.
        shoot("9. Shooting");                                            // 9.

        flowerServo.setPosition(RAMP_UP);                                // ramp UP before the corner run
        runPath(path4Approach, "10. Path 4 -> toward the corner balls", CORNER_PATH_SPEED);       // 10.
        runPath(path4Intake, "10. Path 4 -> through the corner balls (slow)", CORNER_INTAKE_PATH_SPEED);
        holdFor(CORNER_INTAKE_SEC, "10. Intaking in corner");
        aimOffsetDeg = LAST_AIM_OFFSET_DEG;                              // already aimed by the time it arrives
        speedBoost = LAST_SHOTS_SPEED_SCALE;                             // last 4 (1.0 = AutoV6 speeds)
        intakeOn = false;                                                // intake OFF from the corner to the shooting spot
        runPath(path5, "11. Path 5 -> back to the shooting spot");       // 11.
        holdFor(LAST_SHOT_PAUSE_SEC, "12. Settling before the last shots");
        intakeOn = true;                                                 // ...back on after the 0.25 s wait, for shooting
        shoot("12. Shooting from the shooting spot");                    // 12.
        aimOffsetDeg = 0;
        speedBoost = 1.0;

        turretToFront = true;                                            // 13. (intake stays on the whole match)                                            // turret to 0 (front) for TeleOp
        runPath(park, "13. Park");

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

    /** From the far wall the red tags face away until the HIVE tips, so the first red tag seen = it came down. */
    private void waitForRedHive() {
        ElapsedTime timer = new ElapsedTime();
        int frames = 0;
        while (opModeIsActive() && frames < RED_TAG_CONFIRM_FRAMES && timer.seconds() < TIP_TIMEOUT_SEC) {
            frames = seesRedTag() ? frames + 1 : 0;
            step = String.format("1. Waiting for red HIVE to tip (%.1f s, red tag %d/%d)",
                    timer.seconds(), frames, RED_TAG_CONFIRM_FRAMES);
            updateRobot();
            telemetry.update();
        }
    }

    private boolean seesRedTag() {
        for (TagObservation tag : HiveTagGeometry.readTags(limelight.getLatestResult(), blueAlliance())) {
            if (tag.info.hive == Hive.RED) return true;
        }
        return false;
    }

    /** Wait (briefly) until the launcher is at speed and the turret is on target, then feed for SHOOT_SEC. */
    private void shoot(String status) {
        aimRobot(status);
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
        aimRobot(status);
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


    // ======================= NO TURRET: the ROBOT turns to aim (FixedTurret) =======================
    /** NO TURRET autos: the robot turns until the launcher is within this of the goal, deg. */
    private static final double ROBOT_AIM_TOLERANCE_DEG = 1.5;
    /** NO TURRET autos: give up turning after this long and shoot anyway, s. */
    private static final double ROBOT_AIM_TIMEOUT_SEC = 1.5;

    /** True for the NO TURRET autos (fixed launcher): the robot turns to aim instead of a turret. */
    protected boolean robotAims() {
        return turret instanceof FixedTurret;
    }

    /** NO TURRET: turn the robot in place (holding its x / y) until the launcher points at the goal. */
    private void aimRobot(String status) {
        if (!robotAims()) return;
        step = status + " (turning the robot to aim)";
        ElapsedTime timer = new ElapsedTime();
        double heldHeading = Double.NaN;
        updateRobot();
        while (opModeIsActive() && timer.seconds() < ROBOT_AIM_TIMEOUT_SEC) {
            Pose pose = follower.pose();
            if (Double.isNaN(turretTarget)) break;
            double wanted = pose.heading() + Math.toRadians(turretTarget); // FixedTurret: target = turn still needed
            if (Double.isNaN(heldHeading) || Math.abs(Math.toDegrees(wrapRad(wanted - heldHeading))) > 1.0) {
                heldHeading = wanted;
                follower.hold(PoseFactory.radians().of(pose.x(), pose.y(), heldHeading));
            }
            if (Math.abs(turretTarget) <= ROBOT_AIM_TOLERANCE_DEG) break;
            updateRobot();
            telemetry.update();
        }
    }

    private static double wrapRad(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    // ======================= EVERY LOOP =======================

    /** Drive, aim the turret, run the launcher / intake / transfer. Call once per loop. */
    private void updateRobot() {
        follower.update();
        turret.update(); // Axon encoder
        Pose pose = follower.pose();
        turret.updateHeading(pose.heading());
        goal.update(pose.y());
        if (rampDropPending && Math.hypot(pose.x() - RAMP_DROP_X, pose.y() - RAMP_DROP_Y) <= RAMP_DROP_RADIUS_IN) {
            rampDropPending = false;
            flowerServo.setPosition(RAMP_DOWN); // on path 1, at the drop point: ramp DOWN for the first FLOWER
        }

        if (!mechanismsOn) {
            if (turretToFront) turret.holdDeg(0); // parked: keep the turret locked at front for TeleOp
            else turret.stop();
            launcher.stopMotors();
            intake.setPower(started ? INTAKE_POWER : 0); // intake runs at full power from START to the end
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
        Flywheel.KP = longRange ? Math.max(LONG_RANGE_KP, normalKp) : normalKp; // same as AutoV6
        Flywheel.BOOST_BELOW_FRACTION = longRange ? LONG_RANGE_BOOST_BELOW : NORMAL_BOOST_BELOW;
        Flywheel.BOOST_EXIT_FRACTION = longRange ? LONG_RANGE_BOOST_EXIT : NORMAL_BOOST_EXIT;
        launchTps = speedBoost * LAUNCH_SCALE * LAUNCH_EXTRA_SCALE * (longRange ? LONG_RANGE_SPEED_SCALE : 1.0)
                * FlywheelSpeedTable.velocityFor(distance); // same as AutoV6
        launcher.setMotorRPM(Flywheel.ticksPerSecToRpm(launchTps)); // must run every loop

        intake.setPower(intakeOn ? INTAKE_POWER : 0);
        transfer.setPower(feeding ? feedPower : TRANSFER_DOWN_POWER);
        addTelemetry(pose);
    }

    private void stopAll() {
        turret.stop();
        launcher.stopMotors();
        // Flywheel's settings are static: put them back so TeleOp doesn't start with the long-range ones
        Flywheel.KP = teleOpKp;
        Flywheel.BOOST_BELOW_FRACTION = NORMAL_BOOST_BELOW;
        Flywheel.BOOST_EXIT_FRACTION = NORMAL_BOOST_EXIT;
        intake.setPower(0);
        transfer.setPower(0);
        limelight.stop();
    }

    private void addTelemetry(Pose pose) {
        telemetry.addData("Step", step);
        telemetry.addData("Pose", "(%.1f, %.1f) %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Aiming at", "%s cell (%.1f, %.1f)", goal.aimingTop() ? "TOP" : "BOTTOM", goal.x(), goal.y());
        telemetry.addData("Turret", "%.1f° -> %s", turret.angleDeg(),
                Double.isNaN(turretTarget) ? "-" : String.format("%.1f°", turretTarget));
        telemetry.addData("Launcher", "%.0f / %.0f ticks/s%s%s", launcher.getTicksPerSec(), launchTps,
                launcher.isBoosting() ? "  BOOST" : "", longRange ? "  LONG RANGE" : "");
        telemetry.addData("Intake / transfer", "%s / %s", intakeOn ? "IN" : "off", feeding ? "FEEDING" : "down");
    }
}
