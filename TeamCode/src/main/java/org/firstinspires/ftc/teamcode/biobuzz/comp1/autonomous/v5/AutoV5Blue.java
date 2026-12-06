package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v5;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.FlywheelSpeedTable;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.advanced.Flywheel;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.pedro.Constants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.BlueHiveGoal;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.AryanAxonTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.Hive;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.TagObservation;

/**
 * Auto V5 (BLUE): the byte-for-byte same routine as AutoV5 (red). NOTHING changes but the positions of the things on
 * the field:
 *   - the paths are PathsV5 mirrored across x = 72 (PathsV5Blue: blue x = 144 - red x, y unchanged, blue heading =
 *     180 - red heading),
 *   - the turret aims at the BLUE HIVE (BlueHiveGoal, x 84.75) instead of the red one,
 *   - step 1 waits for the BLUE HIVE to tip (blue AprilTags 38-45) instead of the red one,
 *   - the turret aim corrections are the red ones with the sign flipped (a "further LEFT" correction on red is
 *     "further RIGHT" on blue).
 * Every timing, power, launcher speed and step is identical to AutoV5 - if you tune one of those, change both.
 *
 * The whole time: intake ON, flower ramp DOWN, launcher spinning at the speed for the current distance (same table as
 * the TeleOp), turret aiming at the blue HIVE cell on the robot's half of the field (odometry).
 *
 *   1. Ramp down, wait for the blue HIVE to tip (Limelight sees a blue tag)
 *   2. Shoot the 4 preloads
 *   3. Path 1 -> lined up in front of the far wall FLOWER, then straight INTO the FLOWER (slower)
 *   4+5. Intake from the FLOWER while SHOOTING (the transfer feeds the launcher the whole time, it does not wait
 *        for all 4 balls)
 *   6. Path 2 -> blue wall FLOWER
 *   7. Intake from that FLOWER
 *   8. Path 3 -> shooting spot
 *   9. Shoot
 *  10. Path 4 -> corner, intaking on the way (+ a short hold in the corner)
 *  11. Path 5 -> back to the shooting spot (path 3 end), aiming on the way; launcher held at the step-9 speed
 *  12. Pause 0.25 s, shoot from there
 *  13. Park path, intake off, turret locked at 0 for TeleOp
 *
 * BEFORE PRESSING INIT
 *   1. Robot at PathsV5Blue (115.0, 133.7) facing the audience (heading 270), STILL while the Pinpoint
 *      calibrates.
 *   2. TURRET POINTING STRAIGHT OUT THE ROBOT FRONT: the Axon servo turret (AryanAxonTurret) takes "front" at INIT
 *      once the Axon is awake - wait for "TURRET ZERO: zeroed" on telemetry.
 *   3. 4 preloads loaded. Nothing moves until START.
 */
// Replaced by DCI2AutoFarBlue (the field is rotated 180 deg for blue, not mirrored). Kept for reference.
@Disabled
@Autonomous(name = "BioBuzz Auto V5 BLUE (full)", group = "BioBuzz")
public class AutoV5Blue extends LinearOpMode {

    // ======================= TIMING (same as AutoV5 - tune both) =======================
    /** Wait this long for the HIVE to tip, then go anyway. POSITIVE_INFINITY = wait as long as it takes. */
    private static final double TIP_TIMEOUT_SEC = Double.POSITIVE_INFINITY;
    private static final int BLUE_TAG_CONFIRM_FRAMES = 5;
    /** Before feeding: wait (up to this) for the launcher to be at speed and the turret on target. */
    private static final double READY_TIMEOUT_SEC = 0.6;
    /** How long the transfer feeds per shot (long enough for all 4 balls). */
    private static final double SHOOT_SEC = 1.6;
    /** Parked at a FLOWER pulling balls out. */
    private static final double FLOWER_INTAKE_SEC = 1.2;
    /** First FLOWER: intake + feed the launcher together for FLOWER_INTAKE_SEC + this (to clear the last ball). */
    private static final double FLOWER_FEED_EXTRA_SEC = 0.7;
    /** Extra time sitting in the corner after path 4 to finish grabbing balls. */
    private static final double CORNER_INTAKE_SEC = 0.3;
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
    /**
     * Turret aim corrections, degrees (+ = further LEFT). These are the AutoV5 (red) numbers with the sign flipped:
     * they are corrections to a turret angle that is itself negated by the mirror, so the correction is negated too.
     */
    private static final double PRELOAD_AIM_OFFSET_DEG = -13.0;  // red +13.0
    private static final double FLOWER1_AIM_OFFSET_DEG = 10.0;   // red -10.0
    private static final double LAST_AIM_OFFSET_DEG = -5.0;      // red +5.0
    private static final double TRANSFER_DOWN_POWER = 0.5;   // down, away from the launcher, when not shooting
    private static final double RAMP_DOWN = 0.330;
    private static final double RAMP_UP = 0.935;   // same as the TeleOp
    /** Ready to feed when the launcher is within this of its target and the turret within TURRET_READY_DEG. */
    private static final double AT_SPEED_FRACTION = 0.03;
    private static final double TURRET_READY_DEG = 1.0;

    private Follower follower;
    private AryanAxonTurret turret;
    private Flywheel launcher;
    private DcMotor intake, transfer;
    private Servo flowerServo;
    private Limelight3A limelight;
    private BlueHiveGoal goal;

    private boolean intakeOn = true;
    private boolean feeding = false;
    private boolean mechanismsOn = false;
    /** Added to the turret aim while it is set (degrees, + = left). */
    private double aimOffsetDeg = 0;
    /** Final path: hold the turret at 0 (front) for TeleOp instead of aiming. */
    private boolean turretToFront = false;
    /** Every launch speed in this Auto times this. Same as AutoV5. */
    private static final double LAUNCH_SCALE = 0.95;
    private double launchTps = LAUNCH_SCALE * FlywheelSpeedTable.DEFAULT_TPS;
    /** Once set (after shot 9), the launcher holds this speed instead of following distance (NaN = follow distance). */
    private double lockedTps = Double.NaN;
    /** Pause before the last 4 shots so the robot and launcher settle. */
    private static final double LAST_SHOT_PAUSE_SEC = 0.25;
    private double turretTarget = Double.NaN;
    private String step = "init";

    @Override
    public void runOpMode() {
        turret = new AryanAxonTurret(hardwareMap); // Axon servo turret: zeroed during INIT, must face FRONT
        follower = Constants.create(hardwareMap);
        follower.setPose(PathsV5Blue.start);
        goal = new BlueHiveGoal(PathsV5Blue.start.y());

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
        PathsV5Blue paths = new PathsV5Blue();
        Path path1 = paths.path1(), intoFlower = paths.intoFlower(), path2 = paths.path2(), path3 = paths.path3(),
                path4 = paths.path4(), path5 = paths.path5(), park = paths.park();

        // INIT: odometry only (nothing moves). Check the start pose on telemetry.
        while (opModeInInit()) {
            follower.update();
            turret.update(); // wakes the Axon and takes "front" once its reading is steady
            Pose p = follower.pose();
            telemetry.addLine("Auto V5 BLUE ready. Turret facing robot FRONT? 4 preloads in?");
            telemetry.addData("TURRET ZERO", turret.zeroStatus());
            telemetry.addData("Turret", "%+.1f°  (%.3f V)", turret.angleDeg(), turret.volts());
            telemetry.addData("Pose", "(%.1f, %.1f) %.1f°  (should be 115.0, 133.7, 270)",
                    p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.update();
        }
        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        // START: everything on
        mechanismsOn = true;
        flowerServo.setPosition(RAMP_DOWN);                              // 1. ramp down right away
        intakeOn = true;

        waitForBlueHive();                                               // 1. wait for the tip
        limelight.stop();
        aimOffsetDeg = PRELOAD_AIM_OFFSET_DEG;
        shoot("2. Shooting preloads");                                   // 2.
        aimOffsetDeg = 0;

        runPath(path1, "3. Path 1 -> in front of far wall FLOWER");       // 3.
        // The end of this path is ~2 in INSIDE the FLOWER, so the robot can never reach it. Stop as soon as the robot
        // stops moving (it's touching the FLOWER) and hold THAT spot.
        runPathUntilStalled(intoFlower, "3. Into the FLOWER (slow)", INTO_FLOWER_SPEED);
        aimOffsetDeg = FLOWER1_AIM_OFFSET_DEG;
        intakeWhileShooting(FLOWER_INTAKE_SEC + FLOWER_FEED_EXTRA_SEC, "4+5. Intaking + shooting at FLOWER");
        aimOffsetDeg = 0;

        runPathUntilStalled(path2, "6. Path 2 -> blue wall FLOWER", 1.0); // 6.
        holdFor(FLOWER_INTAKE_SEC, "7. Intaking from FLOWER");           // 7.
        runPath(path3, "8. Path 3 -> shooting spot");                    // 8.
        shoot("9. Shooting");                                            // 9.
        // The last 4 are shot from this same spot: keep the launcher at THIS speed from here on.
        lockedTps = launchTps;

        flowerServo.setPosition(RAMP_UP);                                // ramp UP before the corner run
        runPath(path4, "10. Path 4 -> corner (intaking)");               // 10.
        holdFor(CORNER_INTAKE_SEC, "10. Intaking in corner");
        aimOffsetDeg = LAST_AIM_OFFSET_DEG;                              // already aimed by the time it arrives
        runPath(path5, "11. Path 5 -> back to the shooting spot");       // 11.
        holdFor(LAST_SHOT_PAUSE_SEC, "12. Settling before the last shots");
        shoot("12. Shooting from the shooting spot");                    // 12.
        aimOffsetDeg = 0;

        intakeOn = false;                                                // 13.
        turretToFront = true;                                            // turret to 0 (front) for TeleOp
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

    /** From the far wall the blue tags face away until the HIVE tips, so the first blue tag seen = it came down. */
    private void waitForBlueHive() {
        ElapsedTime timer = new ElapsedTime();
        int frames = 0;
        while (opModeIsActive() && frames < BLUE_TAG_CONFIRM_FRAMES && timer.seconds() < TIP_TIMEOUT_SEC) {
            frames = seesBlueTag() ? frames + 1 : 0;
            step = String.format("1. Waiting for blue HIVE to tip (%.1f s, blue tag %d/%d)",
                    timer.seconds(), frames, BLUE_TAG_CONFIRM_FRAMES);
            updateRobot();
            telemetry.update();
        }
    }

    /** True if any BLUE HIVE tag (38-45) is in the frame. Red tags are ignored. */
    private boolean seesBlueTag() {
        for (TagObservation tag : HiveTagGeometry.readTags(limelight.getLatestResult())) {
            if (tag.info.hive == Hive.BLUE) return true;
        }
        return false;
    }

    /** Wait (briefly) until the launcher is at speed and the turret on target, then feed for SHOOT_SEC. */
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

    /** speedFraction: 0..1 of top speed for just this path (Foresight's maxPathSpeed), restored . */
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
            Constants.foresightConfig.maxPathSpeed.set(speedFraction >= 1.0 ? ForesightConfig.Constraint.NONE : speedFraction);
        }
        follower.hold(follower.pose()); // hold where it stopped - no pushing
    }

    /**
     * Intake AND shoot at the same time: wait (briefly) for the launcher / turret like shoot(), then feed the launcher
     * for `seconds` while the intake keeps pulling balls in.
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
        launchTps = !Double.isNaN(lockedTps) ? lockedTps
                : LAUNCH_SCALE * FlywheelSpeedTable.velocityFor(Math.hypot(goal.x() - tx, goal.y() - ty));
        launcher.setMotorRPM(Flywheel.ticksPerSecToRpm(launchTps)); // must run every loop

        intake.setPower(intakeOn ? INTAKE_POWER : 0);
        transfer.setPower(feeding ? TRANSFER_FEED_POWER : TRANSFER_DOWN_POWER);
        addTelemetry(pose);
    }

    private void stopAll() {
        turret.stop();
        launcher.stopMotors();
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
        telemetry.addData("Launcher", "%.0f / %.0f ticks/s%s", launcher.getTicksPerSec(), launchTps,
                launcher.isBoosting() ? "  BOOST" : "");
        telemetry.addData("Intake / transfer", "%s / %s", intakeOn ? "IN" : "OFF", feeding ? "FEEDING" : "down");
    }
}
