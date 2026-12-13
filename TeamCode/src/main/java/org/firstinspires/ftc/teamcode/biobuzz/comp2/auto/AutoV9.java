package org.firstinspires.ftc.teamcode.biobuzz.comp2.auto;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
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
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretDrive;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.FixedTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.RedHiveGoal;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.Hive;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.HiveTilt;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.TagObservation;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.TiltState;
import org.firstinspires.ftc.teamcode.biobuzz.comp2.RobotHandoff;


/**
 * AUTO V9 (RED, close side, Axon turret): V6's routine (GARDEN balls go into the TOP cell from shooting spot 2) with
 * V8's park spot: (13.4, 96.2) facing 125 deg, next to the red HIVE frame. New in V9:
 *   - SECOND SHOTS GO IN THE CELL THAT IS UP: driving up from the GARDEN the camera looks at the HIVE. If the TOP cell is
 *     clearly still down (the preloads did not tip it), it turns back and shoots into the BOTTOM cell like V7. If the
 *     camera can't tell, it does the normal TOP shot.
 *   - PARKS AT THE LAST SECOND: keeps scoring until it only just has time to drive to park, then drops everything.
 *   - Tells the COMP 2 TeleOp where the robot ended (RobotHandoff).
 */
@Autonomous(name = "!!! COMP 2 AUTO CLOSE V9 RED", group = "BioBuzz Comp 2")
public class AutoV9 extends LinearOpMode {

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
    /** Parked at the GARDEN or a FLOWER pulling balls out. */
    private static final double FLOWER_INTAKE_SEC = 1.2; // was 1.5
    /** FLOWER at the end of path 3: intake + feed the launcher together for FLOWER_INTAKE_SEC + this (to clear the last ball). */
    private static final double FLOWER_FEED_EXTRA_SEC = 0.7; // was 1.0
    /** Not used in V6. */
    private static final double CORNER_INTAKE_SEC = 0.3; // was 0.5
    /** runPathUntilStalled: "stopped" = moved less than STALL_MOVE_IN for STALL_SEC (checked after STALL_MIN_SEC). */
    private static final double STALL_MOVE_IN = 0.3;
    private static final double STALL_SEC = 0.15; // was 0.25
    private static final double STALL_MIN_SEC = 0.5;
    /** Speed for path 3 into the FLOWER, fraction of top speed (1.0 = full). */
    private static final double INTO_FLOWER_SPEED = 0.6; // was 0.4
    /** Path 6 into the wall FLOWER (second FLOWER) at this fraction of top speed, so it hits it less hard (was full speed). */
    private static final double WALL_FLOWER_SPEED = 0.6;
    /**
     * LAST-SECOND PARK: be parked by this many seconds after START (the auto is 30 s). The moment the robot only just has
     * time left for the drive (PathsV9.parkDriveSec, from wherever it is), every step is cut short and it goes to park.
     */
    private static final double PARK_BY_SEC = 29.5;
    private boolean outOfTime = false;
    /** HIVE check: this many camera frames in a row must agree (a moving HIVE never counts). */
    private static final int HIVE_CONFIRM_FRAMES = 4;
    /** ...each with at least this many tags. */
    private static final int HIVE_MIN_TAGS = 2;
    private String hiveCheck = "not checked yet";
    /**
     * Auto V6 only: Pedro's max forward / strafe speed x this while the auto runs (1.05 = 5% higher), put back in
     * stopAll() because Constants is shared with the TeleOp and every other auto. The motors are already at full power,
     * so this mostly makes Pedro brake later: watch for overshoot at the FLOWERs and spot 2.
     */
    private static final double DRIVE_MAX_SPEED_SCALE = 1.05;
    private double savedMaxForward = Double.NaN, savedMaxStrafe = Double.NaN;
    /** After START, the launcher spins at least this long before the first shot (and before the robot moves). */
    private static final double SPINUP_SEC = 3.0; // was 2.5
    /** Give up on a path after this long so a stuck robot still runs the rest of the auto. */
    private static final double PATH_TIMEOUT_SEC = 6.0;

    // ======================= MECHANISMS (same as the TeleOp) =======================
    private static final double INTAKE_POWER = 1.0;          // + = in
    private static final double TRANSFER_FEED_POWER = -0.8;  // - = up into the launcher
    /** Added to EVERY shot, degrees (+ = further LEFT). +15 shot ~20 deg too far left, so 20 deg right of that. */
    private static final double AIM_TRIM_DEG = -5.0;
    /** Extra correction on top of AIM_TRIM_DEG, added to EVERY shot, degrees (+ = further RIGHT). Still ~15 deg left. */
    private static final double AIM_EXTRA_RIGHT_DEG = 15.0;
    /** Extra correction on top of the two above, added to EVERY shot, degrees (+ = further LEFT). 15 right was ~11 too far. */
    private static final double AIM_EXTRA_LEFT_DEG = 11.0;
    /** Another correction on top of the ones above, added to EVERY shot, degrees (+ = further LEFT). */
    private static final double AIM_EXTRA_LEFT_2_DEG = 3.5;
    /** Another correction on top of the ones above, added to EVERY shot, degrees (+ = further LEFT). */
    private static final double AIM_EXTRA_LEFT_3_DEG = 2.5;
    /** Turret aim corrections from field testing, degrees (+ = further LEFT). */
    private static final double PRELOAD_AIM_OFFSET_DEG = 0;  // preloads (20 was ~7 deg too far left); also used for the shot at spot 2
    private static final double FLOWER1_AIM_OFFSET_DEG = 0; // shooting while intaking at the path 3 FLOWER (V5 used -10 at this spot)
    // Last shots, at path 7's end (30, 135): with +10 they still went too far RIGHT (robot's view), so 5 more left
    private static final double LAST_AIM_OFFSET_DEG = 38.0; // + = left. 33 was ~4 deg too far right, 23 ~10 deg before that
    private static final double TRANSFER_DOWN_POWER = 0.5;   // down, away from the launcher, when not shooting
    protected static final double RAMP_DOWN = 0.330;
    private static final double RAMP_UP = 0.935;   // same as the TeleOp
    /** Ready to feed when the launcher is within this of its target and the turret within TURRET_READY_DEG. */
    private static final double AT_SPEED_FRACTION = 0.03;
    private static final double TURRET_READY_DEG = 1.0; // was 3 - wait for a tight aim before feeding

    private Follower follower;
    private TurretDrive turret;
    private Flywheel launcher;
    private DcMotor intake, transfer;
    protected Servo flowerServo;
    private Limelight3A limelight;
    private RedHiveGoal goal;

    private boolean intakeOn = true;
    private boolean feeding = false;
    private boolean mechanismsOn = false;
    /** Added to the turret aim while it is set (degrees, + = left). */
    protected double aimOffsetDeg = 0;
    /** Final path: hold the turret at 0 (front) for TeleOp instead of aiming. */
    private boolean turretToFront = false;
    /** Every launch speed in this Auto times this (1.0 = the speed table as is). */
    private static final double LAUNCH_SCALE = 1.0; // same as V5: 100% of FlywheelSpeedTable
    /** Extra launcher speed on top of LAUNCH_SCALE, for EVERY shot (1.02 = 2% faster). */
    private static final double LAUNCH_EXTRA_SCALE = 1.02;
    /** Extra launcher speed for the FIRST shot (preloads) only, on top of the two above (1.01 = 1% faster). */
    private static final double PRELOAD_LAUNCH_EXTRA_SCALE = 1.01; // preloads: 2% less than 1.03 (1.03 x 0.98)
    /** Launcher scale for the current shot only (PRELOAD_LAUNCH_EXTRA_SCALE until the preloads are shot, then 1). */
    protected double shotLaunchScale = 1.0;
    /** Second shot (after the GARDEN): was ~3% too fast. */
    protected static final double SECOND_LAUNCH_SCALE = 0.95; // 2% less than 0.97 (0.97 x 0.98)
    /** Pause before the second shot so the robot settles after the drive. */
    protected static final double SECOND_SHOT_PAUSE_SEC = 0.25;
    /**
     * Extra launcher speed for the LAST shots only (on top of LAUNCH_EXTRA_SCALE). With the +2.5% now on every speed
     * (FlywheelSpeedTable.SPEED_SCALE 1.025), 1.025 here makes the last shots +5% vs before that change.
     */
    private static final double LAST_LAUNCH_EXTRA_SCALE = 0.995; // was 1.025, ~3% too fast (1.025 x 0.97)
    /** While set: put the ramp UP once the robot's x reaches this (pulled out of the wall FLOWER). NaN = off. */
    private double rampUpAtX = Double.NaN;
    /** Time since START (reset at START), for the park deadline. */
    private final ElapsedTime sinceStart = new ElapsedTime();
    /** True once the park drive has begun (the park deadline no longer cuts anything). */
    private boolean parking = false;
    private double launchTps = Double.isNaN(FIXED_LAUNCH_TPS)
            ? LAUNCH_SCALE * LAUNCH_EXTRA_SCALE * FlywheelSpeedTable.DEFAULT_TPS : FIXED_LAUNCH_TPS;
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
    /** If set, the launcher holds this speed instead of following distance. Never set in V6 (NaN = follow distance). */
    /**
     * ONE launcher speed for the WHOLE auto, ticks/s: every shot uses exactly this (no distance table, no per-shot
     * or long-range speed scales). Double.NaN = back to speed from distance.
     */
    private static final double FIXED_LAUNCH_TPS = 1441;
    private double lockedTps = FIXED_LAUNCH_TPS;
    /** The LAST shots (from path 7's spot, further away) use FIXED_LAUNCH_TPS x this. */
    private static final double LAST_FIXED_LAUNCH_SCALE = 1.0; // 1.05 = last shots 5% faster
    /** Multiplies lockedTps (LAST_FIXED_LAUNCH_SCALE for the last shots, else 1). */
    private double fixedLaunchScale = 1.0;
    /** Pause before the last shots so the robot and launcher settle. */
    private static final double LAST_SHOT_PAUSE_SEC = 0.25;
    /**
     * From this time after START the turret goes to 0 (front) and stays there, whatever the auto is still doing, so it is
     * already AT front when the auto ends (TeleOp takes "front" from where the turret is at its INIT). 1.5 s to swing.
     */
    private static final double TURRET_FRONT_AT_SEC = 28.5;
    private double turretTarget = Double.NaN;
    private String step = "init";

    /** The turret this auto drives. Axon servo here; the MOTOR TURRET autos return a MotorTurret. */
    protected TurretDrive createTurret() {
        return new AryanAxonTurret(hardwareMap);
    }

    @Override
    public void runOpMode() {
        RobotHandoff.clear(); // a pose from an earlier run is not where the robot is now
        normalKp = Flywheel.KP;
        turret = createTurret(); // zeroed during INIT, must face FRONT
        follower = Constants.create(hardwareMap);
        follower.setPose(PathsV9.start);
        goal = new RedHiveGoal(PathsV9.start.y());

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
        PathsV9 paths = new PathsV9();
        buildStep3Paths(paths); // during INIT, so START is instant
        Path path1 = paths.path1(), path2 = paths.path2(), path3Fast = paths.path3Fast(), path3Slow = paths.path3Slow(),
                path5 = paths.path5(), path6 = paths.path6(),
                path7 = paths.path7();

        // INIT: odometry only (nothing moves). The pose shown is just what setPose() set: place the robot by hand.
        while (opModeInInit()) {
            follower.update();
            turret.update(); // wakes the Axon and takes "front" once its reading is steady
            Pose p = follower.pose();
            telemetry.addLine("Auto V9 ready. Turret facing robot FRONT? 4 preloads in?");
            telemetry.addData("TURRET ZERO", turret.zeroStatus());
            telemetry.addData("Turret", "%+.1f°  (%s)", turret.angleDeg(), turret.encoderText());
            telemetry.addData("Pose", "(%.1f, %.1f) %.1f°  (should be 53.0, 8.0, 90)",
                    p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.update();
        }
        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        // START: everything on
        savedMaxForward = Constants.foresightConfig.maxAchievableForwardVelocity.get();
        savedMaxStrafe = Constants.foresightConfig.maxAchievableStrafeVelocity.get();
        Constants.foresightConfig.maxAchievableForwardVelocity.set(savedMaxForward * DRIVE_MAX_SPEED_SCALE);
        Constants.foresightConfig.maxAchievableStrafeVelocity.set(savedMaxStrafe * DRIVE_MAX_SPEED_SCALE);
        mechanismsOn = true;
        flowerServo.setPosition(RAMP_UP);   // ramp UP except while intaking from the GARDEN / a FLOWER (same as the TeleOp)
        intakeOn = true;
        shotLaunchScale = PRELOAD_LAUNCH_EXTRA_SCALE; // first shot only: launcher 3% faster (spins up to it from START)
        sinceStart.reset();

        // 1. NO waiting for the HIVE to tip any more (it could wait forever): spin up SPINUP_SEC, then shoot the preloads
        //    (waitForRedHive() is still below if it is ever wanted again). The Limelight stays on for step 3's HIVE check.
        // Launcher has been spinning since START: make sure it has had SPINUP_SEC before the first shot / moving
        holdFor(SPINUP_SEC - sinceStart.seconds(), "1. Launcher spinning up");
        aimOffsetDeg = PRELOAD_AIM_OFFSET_DEG;
        shoot("1. Shooting preloads");
        aimOffsetDeg = 0;
        shotLaunchScale = 1.0;

        // 2. Path 1 -> GARDEN (ends against the wall: stop pushing once stalled), intake there
        flowerServo.setPosition(RAMP_UP);                              // ramp stays UP for the GARDEN
        runPathUntilStalled(path1, "2. Path 1 -> GARDEN");
        holdFor(FLOWER_INTAKE_SEC, "2. Intaking from GARDEN");
        flowerServo.setPosition(RAMP_UP);

        // 3. Shoot the GARDEN balls, then drive to just below the FLOWER
        shootGardenBallsThenGoToFlower();

        // 4. Path 3 -> INTO the FLOWER (47, 130) slowly, like V5's first FLOWER: stop pushing once it's touching,
        //    then intake AND shoot together (balls go straight through to the launcher)
        runPathUntilStalled(path3Slow, "4. Path 3 -> into the FLOWER (slow)", INTO_FLOWER_SPEED);
        aimOffsetDeg = FLOWER1_AIM_OFFSET_DEG;
        intakeWhileShooting(FLOWER_INTAKE_SEC + FLOWER_FEED_EXTRA_SEC, "4. Intaking + shooting at FLOWER");
        aimOffsetDeg = 0;
        flowerServo.setPosition(RAMP_UP);

        // 5. Path 5 -> straight from the FLOWER to the corner, then path 6 -> to the wall FLOWER, intaking the whole way.
        //    Ramp DOWN for the whole trip to the wall FLOWER.
        flowerServo.setPosition(RAMP_DOWN);                              // FLOWER ramp DOWN to pull balls out
        runPath(path5, "5. Path 5 -> corner (intaking)");
        // Path 6 ends 2 in short of the old spot so it stops pushing into the wall FLOWER (stall check kept as a backup)
        runPathUntilStalled(path6, "5. Path 6 -> into the wall FLOWER", WALL_FLOWER_SPEED);
        holdFor(FLOWER_INTAKE_SEC, "5. Intaking from wall FLOWER");

        // 6. Path 7 -> back to (47, 130), shoot the last balls. Ramp stays DOWN while pulling straight back out of the
        //    wall FLOWER and goes UP once the robot is 10 in out (x = 19, path 7's back-out point)
        rampUpAtX = 19.0;
        aimOffsetDeg = LAST_AIM_OFFSET_DEG;                              // already aimed by the time it arrives
        shotLaunchScale = LAST_LAUNCH_EXTRA_SCALE;                       // and spun up to the faster speed on the way
        fixedLaunchScale = LAST_FIXED_LAUNCH_SCALE;                      // +5%: the last spot is further
        runPath(path7, "6. Path 7 -> last shooting spot");
        rampUpAtX = Double.NaN;
        flowerServo.setPosition(RAMP_UP);                                // make sure it is up
        holdFor(LAST_SHOT_PAUSE_SEC, "6. Settling before the last shots");
        shoot("6. Last shots");
        shotLaunchScale = 1.0;
        fixedLaunchScale = 1.0;
        aimOffsetDeg = 0;

        // 7. Park: intake off, turret to 0 (front) for TeleOp. From wherever the robot is: after the last shots, or
        //    earlier if running() said there is only just time left to park.
        limelight.stop();
        String why = outOfTime ? "LAST SECOND" : "all shots done";
        parking = true;
        feeding = false;
        intakeOn = false;
        turretToFront = true;
        boolean atWallFlower = follower.pose().x() < 19.0 && follower.pose().y() < PathsV9.TURN_BACK_MAX_Y;
        if (outOfTime && atWallFlower) {
            flowerServo.setPosition(RAMP_DOWN);                          // still in the wall FLOWER: back out first,
            rampUpAtX = 19.0;                                            // same as step 6
        } else {
            flowerServo.setPosition(RAMP_UP);
        }
        runPath(parkPath(paths, follower.pose()), String.format("7. Park (%s, started at %.1f s)", why, sinceStart.seconds()));

        flowerServo.setPosition(RAMP_UP);                                // make sure it is up

        // Done: hold the park spot, everything else off
        mechanismsOn = false;
        step = "Done - parked";
        while (opModeIsActive()) {
            updateRobot();
            telemetry.update();
        }
        stopAll();
    }

    // ======================= STEP 3 =======================
    private Path step3ToShot, step3ToFlower, bottomShotToFlower;
    private PathsV9 step3Paths;
    /** V7's aim correction for the bottom shooting spot: cancels the AIM_* trims (-3 deg), which were tuned elsewhere. */
    private static final double BOTTOM_SHOT_AIM_OFFSET_DEG = 3.0;

    /** The park drive, from wherever the robot is after the last shots. Straight to PathsV9's park spot. */
    protected Path parkPath(PathsV9 paths, Pose from) {
        return paths.parkFrom(from);
    }

    /** Builds step 3's paths during INIT: path 2 to shooting spot 2, then path 3 (fast part). */
    protected void buildStep3Paths(PathsV9 paths) {
        step3ToShot = paths.path2();
        step3ToFlower = paths.path3Fast();
        bottomShotToFlower = paths.bottomShotToFlower();
        step3Paths = paths;
    }

    /**
     * Step 3, after intaking at the GARDEN: drives path 2 to shooting spot 2 (top half, shoots into the TOP
     * cell), then path 3's fast part to just below the FLOWER with the ramp DOWN. On the way up the camera checks the
     * HIVE: if the TOP cell is down, these balls go into the BOTTOM cell instead.
     */
    protected void shootGardenBallsThenGoToFlower() {
        shotLaunchScale = SECOND_LAUNCH_SCALE;                           // 3% slower (spins down to it on the way)
        boolean topCellDown = runPathCheckingHive(step3ToShot, "3. Path 2 -> shooting spot 2 (checking the HIVE)");
        limelight.stop();
        if (topCellDown) {
            shootGardenBallsIntoBottomCell();
            return;
        }
        aimOffsetDeg = PRELOAD_AIM_OFFSET_DEG;
        holdFor(SECOND_SHOT_PAUSE_SEC, "3. Settling before the spot 2 shots");
        shoot("3. Shooting at spot 2");
        aimOffsetDeg = 0;
        shotLaunchScale = 1.0;
        flowerServo.setPosition(RAMP_DOWN);                              // FLOWER ramp DOWN to pull balls out
        runPath(step3ToFlower, "4. Path 3 -> below the FLOWER (full speed)");
    }

    /** The TOP cell is down: turn back to V7's bottom shooting spot, shoot there, then up to just below the FLOWER. */
    private void shootGardenBallsIntoBottomCell() {
        runPath(step3Paths.toBottomShot(follower.pose()), "3. TOP cell is DOWN -> bottom shooting spot");
        aimOffsetDeg = BOTTOM_SHOT_AIM_OFFSET_DEG;
        holdFor(SECOND_SHOT_PAUSE_SEC, "3. Settling before the bottom-cell shots");
        shoot("3. Shooting into the BOTTOM cell");
        aimOffsetDeg = 0;
        shotLaunchScale = 1.0;
        flowerServo.setPosition(RAMP_DOWN);                              // FLOWER ramp DOWN to pull balls out
        runPath(bottomShotToFlower, "4. Bottom spot -> below the FLOWER");
    }

    /**
     * runPath, but the camera watches our HIVE on the way. Returns true (and stops following the path) as soon as it is
     * sure the TOP cell is DOWN: HIVE_CONFIRM_FRAMES new frames in a row with the BOTTOM (audience) cell resting up.
     * Anything else - TOP cell up, still swinging, no tags, no camera - finishes the path and returns false.
     */
    private boolean runPathCheckingHive(Path path, String status) {
        step = status;
        hiveCheck = "looking, no tags yet";
        follower.follow(path);
        ElapsedTime timer = new ElapsedTime();
        double lastStamp = Double.NaN;
        TiltState last = TiltState.UNKNOWN;
        int frames = 0;
        boolean done = false;
        while (running() && follower.isBusy() && timer.seconds() < PATH_TIMEOUT_SEC) {
            updateRobot();
            telemetry.update();
            if (done) continue;
            if (follower.pose().y() > PathsV9.TURN_BACK_MAX_Y) {
                done = true;
                hiveCheck = "not sure (last: " + last.label + ") - normal TOP shot";
                continue;
            }
            LLResult result = limelight.getLatestResult();
            if (result == null || !result.isValid() || result.getTimestamp() == lastStamp) continue;
            lastStamp = result.getTimestamp();
            HiveTilt tilt = HiveTagGeometry.measureHive(HiveTagGeometry.readTags(result, blueAlliance()), Hive.RED);
            if (tilt.tagCount < HIVE_MIN_TAGS) continue;
            frames = tilt.state == last ? frames + 1 : 1;
            last = tilt.state;
            hiveCheck = String.format("%s  (%d/%d frames)", last.label, frames, HIVE_CONFIRM_FRAMES);
            if (frames < HIVE_CONFIRM_FRAMES) continue;
            if (last == TiltState.AUDIENCE_UP) {
                hiveCheck = "TOP cell DOWN - shooting the BOTTOM cell";
                return true;
            }
            if (last == TiltState.SCORING_UP) {
                hiveCheck = "TOP cell up - normal TOP shot";
                done = true;
            }
        }
        return false;
    }

    // ======================= STEPS =======================

    /**
     * Waits until the Limelight sees a red tag RED_TAG_CONFIRM_FRAMES loops in a row. Written for V5's far-wall start,
     * where the red tags face away until the HIVE tips; from V6's audience-side start they may be visible before it.
     */
    /**
     * Still OK to keep doing the current step. LAST-SECOND PARK: turns false once there is only just enough time left to
     * drive to the park spot from where the robot is now. Then every step ends at once and runOpMode goes to the park.
     */
    private boolean running() {
        if (!opModeIsActive()) return false;
        if (parking) return true;
        Velocity v = follower.velocity();
        double parkSec = step3Paths.parkDriveSec(follower.pose(), Math.hypot(v.vx, v.vy));
        if (sinceStart.seconds() >= PARK_BY_SEC - parkSec) outOfTime = true;
        return !outOfTime;
    }

    private void waitForRedHive() {
        ElapsedTime timer = new ElapsedTime();
        int frames = 0;
        while (running() && frames < RED_TAG_CONFIRM_FRAMES && timer.seconds() < TIP_TIMEOUT_SEC) {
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

    /** Wait (briefly, READY_TIMEOUT_SEC max) until the turret is on target - NOT the launcher - then feed for SHOOT_SEC. */
    protected void shoot(String status) {
        aimRobot(status);
        ElapsedTime timer = new ElapsedTime();
        step = status + " (waiting for the turret)";
        while (running() && timer.seconds() < READY_TIMEOUT_SEC && !turretAimed()) { // launcher NOT waited for
            updateRobot();
            telemetry.update();
        }
        feeding = true;
        step = status;
        timer.reset();
        while (running() && timer.seconds() < SHOOT_SEC) {
            updateRobot();
            telemetry.update();
        }
        feeding = false;
    }

    private boolean turretAimed() {
        return !Double.isNaN(turretTarget) && Math.abs(turretTarget - turret.angleDeg()) <= TURRET_READY_DEG;
    }

    private boolean readyToShoot() {
        boolean atSpeed = launcher.getTicksPerSec() >= launchTps * (1 - AT_SPEED_FRACTION);
        boolean aimed = !Double.isNaN(turretTarget) && Math.abs(turretTarget - turret.angleDeg()) <= TURRET_READY_DEG;
        return atSpeed && aimed;
    }

    protected void runPath(Path path, String status) {
        runPath(path, status, 1.0);
    }

    /** speedFraction: 0..1 of top speed for just this path (Foresight's maxPathSpeed), restored afterwards. */
    private void runPath(Path path, String status, double speedFraction) {
        step = status;
        Constants.foresightConfig.maxPathSpeed.set(speedFraction >= 1.0 ? ForesightConfig.Constraint.NONE : speedFraction);
        try {
            follower.follow(path);
            ElapsedTime timer = new ElapsedTime();
            while (running() && follower.isBusy() && timer.seconds() < PATH_TIMEOUT_SEC) {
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
            while (running() && follower.isBusy() && timer.seconds() < PATH_TIMEOUT_SEC) {
                updateRobot();
                telemetry.update();
                Pose now = follower.pose();
                if (Math.hypot(now.x() - last.x(), now.y() - last.y()) > STALL_MOVE_IN) {
                    last = now;
                    stillTimer.reset();
                } else if (timer.seconds() > STALL_MIN_SEC && stillTimer.seconds() > STALL_SEC) {
                    break; // up against the wall / GARDEN / FLOWER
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
        step = status + " (waiting for the turret)";
        while (running() && timer.seconds() < READY_TIMEOUT_SEC && !turretAimed()) { // launcher NOT waited for
            updateRobot();
            telemetry.update();
        }
        feeding = true;
        step = status;
        timer.reset();
        while (running() && timer.seconds() < seconds) {
            updateRobot();
            telemetry.update();
        }
        feeding = false;
    }

    /** Holds the end of the last path (the follower keeps holding) while everything keeps running. */
    protected void holdFor(double seconds, String status) {
        step = status;
        ElapsedTime timer = new ElapsedTime();
        while (running() && timer.seconds() < seconds) {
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
        while (running() && timer.seconds() < ROBOT_AIM_TIMEOUT_SEC) {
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
        RobotHandoff.save(pose, blueAlliance()); // the TeleOp starts from here
        turret.updateHeading(pose.heading());
        goal.update(pose.y());

        // The auto ends at 30 s even if the last shots / park are still going: lock the turret to front for TeleOp
        if (sinceStart.seconds() >= TURRET_FRONT_AT_SEC) turretToFront = true;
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
                : turret.aimAt(pose.x(), pose.y(), pose.heading(), goal.x(), goal.y(), AIM_TRIM_DEG - AIM_EXTRA_RIGHT_DEG + AIM_EXTRA_LEFT_DEG + AIM_EXTRA_LEFT_2_DEG + AIM_EXTRA_LEFT_3_DEG + aimOffsetDeg);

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
        launchTps = !Double.isNaN(lockedTps) ? lockedTps * fixedLaunchScale
                : LAUNCH_SCALE * LAUNCH_EXTRA_SCALE * shotLaunchScale * (longRange ? LONG_RANGE_SPEED_SCALE : 1.0) * FlywheelSpeedTable.velocityFor(distance);
        launcher.setMotorRPM(Flywheel.ticksPerSecToRpm(launchTps)); // must run every loop

        if (!Double.isNaN(rampUpAtX) && pose.x() >= rampUpAtX) {
            flowerServo.setPosition(RAMP_UP); // pulled out of the wall FLOWER
            rampUpAtX = Double.NaN;
        }

        intake.setPower(intakeOn ? INTAKE_POWER : 0);
        transfer.setPower(feeding ? TRANSFER_FEED_POWER : TRANSFER_DOWN_POWER);
        addTelemetry(pose);
    }

    private void stopAll() {
        // Put Pedro's max speeds back (shared with the TeleOp and the other autos)
        if (!Double.isNaN(savedMaxForward)) Constants.foresightConfig.maxAchievableForwardVelocity.set(savedMaxForward);
        if (!Double.isNaN(savedMaxStrafe)) Constants.foresightConfig.maxAchievableStrafeVelocity.set(savedMaxStrafe);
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
        telemetry.addData("HIVE check", hiveCheck);
        telemetry.addData("Pose", "(%.1f, %.1f) %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Aiming at", "%s cell (%.1f, %.1f)", goal.aimingTop() ? "TOP" : "BOTTOM", goal.x(), goal.y());
        telemetry.addData("Turret", "%.1f° -> %s", turret.angleDeg(),
                Double.isNaN(turretTarget) ? "-" : String.format("%.1f°", turretTarget));
        telemetry.addData("Launcher", "%.0f / %.0f ticks/s%s%s", launcher.getTicksPerSec(), launchTps,
                launcher.isBoosting() ? "  BOOST" : "", longRange ? "  LONG RANGE" : "");
        telemetry.addData("Intake / transfer", "%s / %s", intakeOn ? "IN" : "off", feeding ? "FEEDING" : "down");
    }
}
