package org.firstinspires.ftc.teamcode.biobuzz.comp2.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.FlywheelSpeedTable;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.LauncherConstants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.advanced.Flywheel;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.pedro.Constants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.RedHiveGoal;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.AryanAxonTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretDrive;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.FixedTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.ShootOnMove;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.Hive;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.HiveTilt;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.vision.HiveTagGeometry.TagObservation;
import org.firstinspires.ftc.teamcode.biobuzz.comp2.RobotHandoff;
import org.firstinspires.ftc.teamcode.biobuzz.util.BulkReader;

import java.util.ArrayDeque;
import java.util.List;

/**
 * RED TeleOp: drive anywhere, the Limelight finds the robot on the field from the AprilTags under the HIVE cells
 * (accounting for which way each HIVE is tipped), Pedro keeps tracking it with the Pinpoint, and the turret aims at
 * the red HIVE (bottom cell in the bottom half of the field, top cell in the top half).
 *
 * LOCALIZATION
 *   0. Right after AUTO V9 (same alliance, within a minute) it starts from the auto's last pose: localized from INIT.
 *   1. Otherwise start anywhere. Until the robot is located the turret holds still and telemetry says "SEARCHING".
 *   2. Point the Limelight at a HIVE so it sees at least 2 tags on the same CELL. Their direction gives the
 *      robot heading; their 3D positions (placed on the field using the HIVE tilt) give X/Y. After LOCK_SAMPLES
 *      consistent frames the Pedro pose is set and the robot is "LOCALIZED".
 *   3. From then on the Pinpoint tracks the robot and every tag sighting nudges X/Y (and slowly heading) back
 *      toward vision, so drift is cancelled whenever the HIVE is in view.
 *
 * TURRET: Axon MAX in CR mode ("TurretServo" = Continuous Rotation Servo) + its 4th wire ("TurretEncoder" = Analog
 * Input). Absolute encoder: ZEROED AT INIT - the turret must face the robot FRONT when INIT is pressed. The stops
 * (-270 right .. +90 left of front, AryanAxonTurret.MIN_DEG / MAX_DEG) are measured from front, so front must be right
 * when zeroed. Re-zero any time: face it front, click the gamepad2 RIGHT STICK. Nothing on gamepad1 controls the turret.
 *
 * LAUNCHER: the 72 mm wheel ("launchMotor") runs the WHOLE match at a speed picked from the turret-to-cell distance
 * (FlywheelSpeedTable). Before the robot is localized it runs the measured wall-shot speed.
 * TRANSFER: shoot button = feeds UP. Otherwise it ALWAYS spins backward (down, away from the launcher).
 * SHOOT ON THE MOVE (ShootOnMove, on at start, gamepad2 BACK toggles): the ball keeps the robot's velocity, so the
 * turret aims at a virtual goal shifted against the robot's motion (by velocity x time of flight) and the launcher
 * speed comes from the distance to that virtual goal. Standing still it is exactly the normal aim.
 *
 * DEFENSE (PositionLock, always on): with no stick input the robot locks its spot and heading. If it gets pushed it
 * pushes back, up to full power, and returns to that spot. Any stick input takes over right away. Uses odometry only:
 * camera corrections move the spot too, so they never make the robot drive.
 * CAREFUL: pick the robot up or shove it while this is running and the wheels spin. Press STOP first.
 *
 * gamepad1 (DRIVER - REV USB PS4 Compatible Gamepad REV-31-2983 - just driving, intake, shooting):
 *   left stick         - drive (robot-centric), right stick X - turn
 *   RIGHT REAR BUTTON  - intake on / off. The rear "M" buttons send no signal of their own: program the right one to
 *                        copy CROSS (hold the right M button, press the programming button in the center-back, then
 *                        press CROSS). CROSS on the front does the same.
 *   R1 (right bumper)  - reverse the intake (flip direction)
 *   L2 (left trigger)  - SHOOT (hold): waits until the launcher is at speed and the turret is on target (0.5 s at most,
 *                        then it shoots anyway - ShotGate), then feeds until released. Rumble = just became ready.
 *   TRIANGLE           - SLOW LAUNCH mode on / off: the transfer feeds at 0.5 instead of 0.8
 *   L1 (left bumper)   - hold: flower ramp DOWN (otherwise UP the whole match)
 *   SQUARE (hold)      - DRIVE TO SHOOTING SPOT: the robot drives itself to the spot on its half of the field
 *                        (SpotDriver), then locks there. Letting go or touching a stick stops it. It can't see other
 *                        robots! 3 short rumbles = not localized, or no clear way.
 *                        (NO TURRET TeleOps: the ROBOT turns itself to aim at the goal instead)
 *
 * gamepad2 (OPERATOR - everything technical):
 *   X               - LIMELIGHT on / off (off = no tag locks, corrections or force updates; odometry only)
 *   DPAD LEFT       - FORCE the pose from the Limelight, if it sees a tag (stop the robot first)
 *   B               - forget the pose and re-localize from the tags
 *   Y               - ODOMETRY RESET: robot pushed into the corner (RED: top-left facing DOWN, BLUE: bottom-right
 *                     facing UP), back + side against the walls. The Limelight keeps correcting it if it is on.
 *   BACK            - launch speed mode: AUTO (from distance) <-> MANUAL (preset / manual speed) - starts MANUAL 1440
 *   DPAD RIGHT      - next launch speed PRESET (switches to MANUAL)
 *   DPAD UP / DOWN  - MANUAL: speed +/- 25 ticks/s.  AUTO: trim all auto speeds +/- 2%
 *   A               - turret auto aim on / off (on at start)
 *   left stick X    - MANUAL turret while held (left = counter-clockwise), beats everything. Limits still apply.
 *   LEFT BUMPER     - turret to 0 deg (front) and hold.  RIGHT BUMPER - turret to 90 deg (left) and hold. A = auto aim.
 *   RIGHT STICK CLICK - RE-ZERO THE TURRET: "it points at the FRONT right now" = 0, then holds there.
 *   LEFT STICK CLICK  - shoot on the move on / off (on at start)
 */
@TeleOp(name = "!!! COMP 2 TELEOP RED", group = "BioBuzz Comp 2")
public class AryansTeleOpRed extends LinearOpMode {

    /** BLUE subclasses return true: every AprilTag is read as its 180 deg rotated twin (HiveTagGeometry.rotatedTagId). */
    protected boolean blueAlliance() {
        return false;
    }

    /**
     * ODOMETRY ONLY subclasses return true: no Limelight at all (not even started). The robot is localized from START at
     * odometryStartPose(), and gamepad1 CIRCLE resets the odometry to that pose. gamepad2 X / dpad left / B do nothing.
     */
    protected boolean odometryOnly() {
        return false;
    }

    /**
     * true = the TeleOp-only turret tweaks (TELEOP_TURRET_*: tolerance 1, rest zone 2, softer D) replace part of the
     * tuned AxonTurretController gains. false = the turret runs EXACTLY the tuned AxonTurretController gains.
     */
    protected boolean useTeleOpTurretTweaks() {
        return true;
    }

    /** ODOMETRY ONLY: where the robot starts, and where gamepad1 CIRCLE puts the odometry. */
    protected Pose odometryStartPose() {
        return CORNER_POSE;
    }

    /** Aim point (field inches) for the TOP / BOTTOM cell. Subclasses can move it (default: RedHiveGoal's). */
    protected double goalX(boolean top) {
        return RedHiveGoal.GOAL_X;
    }

    protected double goalY(boolean top) {
        return top ? RedHiveGoal.GOAL_TOP_Y : RedHiveGoal.GOAL_BOTTOM_Y;
    }

    /** The "NO BATT COMP" subclasses return false: the launcher gets no battery-voltage compensation. */
    protected boolean launcherVoltageCompensation() {
        return true;
    }

    // ======================= VISION LOCALIZATION (tune) =======================
    private static final long MAX_STALENESS_MS = 100;
    /** Ignore tags farther than this (3D solve gets noisy). */
    private static final double MAX_TAG_RANGE_IN = 110.0;
    /** First fix, step 1: frames with a heading (2+ tags on one cell) that must agree within HEADING_MAX_SPREAD_DEG. */
    private static final int HEADING_SAMPLES = 5;
    private static final double HEADING_MAX_SPREAD_DEG = 5.0;
    /** First fix, step 2: frames (any tags) whose position must agree within LOCK_MAX_SPREAD_IN. */
    private static final int LOCK_SAMPLES = 8;
    private static final double LOCK_MAX_SPREAD_IN = 4.0;
    /** Lock frames older than this are dropped. */
    private static final double LOCK_WINDOW_SEC = 2.0;
    /** Fraction of the vision error applied per frame once localized (X/Y and heading). */
    private static final double XY_GAIN = 0.2;
    private static final double HEADING_GAIN = 0.05;
    /** A sighting further than this from the current pose is ignored ... */
    private static final double MAX_JUMP_IN = 18.0;
    /** ... unless it keeps happening this many frames in a row (then re-localize). */
    private static final int RELOCK_AFTER_FRAMES = 15;
    /** No vision while spinning faster than this (motion blur). */
    private static final double MAX_TURN_RATE_FOR_VISION_DEG = 120.0;
    private static final double POSE_HISTORY_SEC = 1.0;


    // ======================= TURRET FAILSAFE (gamepad2) =======================
    /** TeleOp-only turret tuning (see where the turret is created). Shared values: tolerance 0.5, KD 0.00009, 0.3. */
    private static final double TELEOP_TURRET_TOLERANCE_DEG = 1.0;
    private static final double TELEOP_TURRET_REST_EXIT_DEG = 2.0;
    private static final double TELEOP_TURRET_KD = 0.00006;
    private static final double TELEOP_TURRET_D_SMOOTHING = 0.15;
    /** gamepad2 left stick X beyond this = manual turret override. */
    private static final double TURRET_OVERRIDE_DEADBAND = 0.15;
    /** gamepad2 LB / RB / Y / re-zero: hold at holdDeg until A turns auto aim back on. */
    private boolean turretHome = false;
    /** Angle (deg, + = left) held while turretHome is true: gamepad2 LB = 0, RB = 90. */
    private static final double TURRET_POSITION_LB = 0;
    private static final double TURRET_POSITION_RB = 90;
    private double holdDeg = 0;
    /** Shoot on the move: aim point / launcher distance corrected for the robot's velocity. */
    private final ShootOnMove shot = ShootOnMove.create();
    private boolean shootOnMove = true;
    /** Auto aim off / not localized: the angle it stopped at, held there (NaN = take the current angle). */
    private double stillDeg = Double.NaN;
    private double lowestBattery = Double.POSITIVE_INFINITY;

    // ======================= TURN FEEL =======================
    /**
     * Turn output = TURN_MAX * stick^TURN_POWER (after the deadband). Higher TURN_POWER = much gentler for small
     * stick pushes, while full stick still reaches TURN_MAX. 1 = straight line (old feel).
     * With 3.0 / 0.9:  25% stick -> 1%,  50% -> 10%,  75% -> 36%,  100% -> 90% turn speed.
     */
    private static final double TURN_POWER = 3.0;
    private static final double TURN_MAX = 0.9;
    /** Right-stick wobble near center ignored (no jump at its edge). */
    private static final double TURN_DEADBAND = 0.05;

    // ======================= DRIVE FEEL =======================
    /**
     * Drive output = DRIVE_EXPO * t^3 + (1 - DRIVE_EXPO) * t, on how far the left stick is pushed (any direction,
     * so diagonals keep their direction). 0 = straight line, 1 = pure cubic. Full stick is still full speed.
     * With 0.4:  25% stick -> 13%,  50% -> 33%,  75% -> 60%,  100% -> 100%.
     */
    private static final double DRIVE_EXPO = 0.4;
    private static final double DRIVE_DEADBAND = 0.05;

    // ======================= INTAKE / TRANSFER / LAUNCHER =======================
    /** Signs from FullLaunch: intake + = in; transfer - = up into the launcher (FullLaunch needed X for this). */
    private static final double INTAKE_POWER = 1.0;
    /** Feed up into the launcher while shooting: 0.8, or 0.5 in SLOW LAUNCH mode (gamepad1 right bumper toggles). */
    private static final double TRANSFER_FEED_SLOW = -0.5;  // slow launch mode
    private static final double TRANSFER_FEED_FULL = -0.8;  // default
    private boolean fullTransfer = true; // starts at 0.8; gamepad1 right bumper toggles slow launch (0.5)
    private double lowestWhileShootingTps = Double.NaN;
    private boolean wasShooting = false;
    private static final double TRANSFER_DOWN_POWER = 0.5;  // backward / away from the launcher, whenever not shooting
    // Launcher control: launcher/advanced/Flywheel (kS + kV + kP, voltage compensation, full-power boost after each
    // ball). The speeds below stay in ticks/s (same numbers as before) and are converted to RPM for Flywheel.
    private static final double TRIGGER_DOWN = 0.5;

    private DcMotor intake, transfer;
    /** Flower ramp servo ("flowerServo"): UP all match, DOWN only while LEFT BUMPER is held. Measured positions. */
    private static final double RAMP_UP = 0.935;
    private static final double RAMP_DOWN = 0.330;
    private Servo flowerServo;
    private final Flywheel launcher = new Flywheel();
    private boolean launcherReady = false;
    private boolean intakeOn = false;
    private double intakeDirection = 1;
    /**
     * MANUAL launch speed presets, ticks/s (before LAUNCH_SCALE), cycled with gamepad2 dpad right. Same three speeds that
     * used to be on gamepad1 X / B / A.
     */
    // 1440 first (the default), then 1400, 1432, 1450, 1470, then the old ones (1370, 1415, 1461)
    private static final double[] PRESET_TPS = {1440, 1400, 1432, 1450, 1470, 1370, 1415, 1461};
    /** gamepad2 dpad up/down step in MANUAL mode, ticks/s. */
    private static final double MANUAL_STEP_TPS = 25;
    /** false = AUTO speed from distance, true = MANUAL (preset / manual speed). gamepad2 BACK toggles. */
    private boolean manualSpeed = true; // starts MANUAL at PRESET_TPS[0] = 1440
    private int presetIndex = 0;
    private double manualTps = PRESET_TPS[0];
    /**
     * Every launch speed in this TeleOp (table AND fixed B/A/X) times this. 1.0 since 12/4: FlywheelSpeedTable now holds
     * the measured speeds themselves (was 0.91 on the old physics table: shots overshot).
     */
    private static final double LAUNCH_SCALE = 1.0; // same as AutoV6 (was 0.965)
    /** Extra launcher speed on every shot, same as AutoV6's LAUNCH_EXTRA_SCALE (1.02 = 2% faster). */
    private static final double LAUNCH_EXTRA_SCALE = 1.02;
    /** AUTO mode trim on gamepad2 dpad up/down (MANUAL mode uses manualTps instead). */
    private static final double TRIM_STEP = 0.02;
    private double speedTrim = 1.0; // table is calibrated on the 1520 wall shot now (was 1.03)
    /**
     * LONG RANGE: past LONG_RANGE_IN (auto speed only) later balls in a burst fell short - the wheel dipped to ~92%.
     * There the launcher uses at least LONG_RANGE_KP (recovers harder between balls) and LONG_RANGE_SPEED_SCALE on the
     * table speed. Drops back below LONG_RANGE_IN - LONG_RANGE_HYSTERESIS_IN. Starting values: tune on the field.
     */
    private static final double LONG_RANGE_IN = 60.0, LONG_RANGE_HYSTERESIS_IN = 3.0;
    private static final double LONG_RANGE_KP = 0.0050;          // was 0.0040 (the 12/4 data was taken at 0.0030)
    private static final double LONG_RANGE_SPEED_SCALE = 1.03;   // +3% (was 1.02); 1.0 = table. Lower if the 1st ball goes long
    /**
     * Long-range DIP BOOST (Flywheel): full power as soon as the wheel is 3% under target (normal 5%), and stay there until
     * it is back within 0.8% (normal 1.5%) - the next ball meets a faster wheel. Normal values restored below 57 in.
     */
    private static final double LONG_RANGE_BOOST_BELOW = 0.03, LONG_RANGE_BOOST_EXIT = 0.008;
    private static final double NORMAL_BOOST_BELOW = 0.05, NORMAL_BOOST_EXIT = 0.015; // Flywheel's own defaults
    private boolean longRange = false;
    /** Launcher kP options (no button any more; kpIndex picks the one used). */
    private static final double[] KP_OPTIONS = {0.001, 0.00082, 0.0015, 0.00162, 0.0018, 0.002};
    private int kpIndex = 1; // 0.00082 (tuned)

    private Follower follower;
    private Limelight3A limelight;
    private TurretDrive turret;
    /** DEFENSE: holds the robot's spot and heading whenever the driver gives no drive input. */
    private final PositionLock positionLock = new PositionLock();
    /** SMART TRIGGER: L2 feeds only once the launcher and turret are ready. */
    private final ShotGate shotGate = new ShotGate();

    // ---- DRIVE TO SHOOTING SPOT (gamepad1 SQUARE held) ----
    /** Give up after this long (blocked by a robot): the position lock takes over. */
    private static final double SPOT_TIMEOUT_SEC = 5.0;
    private boolean spotDriving = false;
    /** SQUARE was already used since it was pressed: it has to be let go before it drives again. */
    private boolean spotUsed = false;
    private double spotStart;
    private String spotStatus = "-";

    private String handoffStatus = "no auto pose - using the AprilTags";

    // ---- loop time ----
    /** Above this the position lock can start to shake (simulated: fine at 40 ms, not at 60 ms). */
    private static final double SLOW_LOOP_MS = 40;
    private double lastLoopTime = Double.NaN, loopMs = 0, worstLoopMs = 0, worstLoopAt = 0;

    private final RedHiveGoal goal = new RedHiveGoal(0);
    private final ElapsedTime clock = new ElapsedTime();

    /** {time sec, x, y, heading} so a sighting can be matched with the pose from when the photo was taken. */
    private final ArrayDeque<double[]> poseHistory = new ArrayDeque<>();
    /** Frames seen while searching. */
    private final ArrayDeque<LockFrame> lockFrames = new ArrayDeque<>();
    private String lockStatus = "no tags";

    /** One Limelight frame kept for the first fix. */
    private static class LockFrame {
        final double time;
        /** Odometry {time, x, y, heading} when the frame was captured. */
        final double[] then;
        final List<TagObservation> tags;
        final HiveTilt red, blue;
        /** Field heading minus odometry heading from this frame's tags, NaN if it had no usable cell. */
        final double dTheta;

        LockFrame(double time, double[] then, List<TagObservation> tags, HiveTilt red, HiveTilt blue, double dTheta) {
            this.time = time;
            this.then = then;
            this.tags = tags;
            this.red = red;
            this.blue = blue;
            this.dTheta = dTheta;
        }
    }

    private boolean localized = false;
    private boolean visionCorrection = true;
    /** gamepad2 X: false = ignore the Limelight completely (no locks, corrections or force updates). */
    private boolean limelightOn = true;

    // ======================= ODOMETRY CORNER RESET (gamepad2 Y) =======================
    /**
     * Robot pushed into the field corner, back and side flat against the walls: RED top-left facing DOWN (the audience),
     * BLUE bottom-right facing UP - on the 180 deg rotated blue field that is the same pose, so one pose serves both.
     * Robot center = wall + half the robot's outside size (Pedro Constants: wheels 16.0 in wide, frame 16.5 in long).
     */
    private static final double FIELD_EDGE_IN = 144.0;
    private static final double CORNER_HALF_WIDTH_IN =
            Math.max(Constants.ROBOT_WIDTH_IN, Constants.WHEEL_SPAN_WIDTH_IN) / 2;    // 8.0  (side against the left wall)
    private static final double CORNER_HALF_LENGTH_IN =
            Math.max(Constants.ROBOT_LENGTH_IN, Constants.WHEEL_SPAN_LENGTH_IN) / 2;  // 8.25 (back against the top wall)
    private static final Pose CORNER_POSE = new Pose(CORNER_HALF_WIDTH_IN, FIELD_EDGE_IN - CORNER_HALF_LENGTH_IN,
            Math.toRadians(270));
    private String odoResetStatus = "-";

    // ======================= FORCE UPDATE (gamepad2 dpad left) =======================
    /** Average this many separate Limelight frames, then set the pose straight to them. */
    private static final int FORCE_FRAMES = 3;
    /** Give up if it can't get those frames in this long (no tag in view), so it can't fire later by surprise. */
    private static final double FORCE_TIMEOUT_SEC = 1.5;
    /** The frames must agree this well, otherwise nothing is changed. */
    private static final double FORCE_MAX_SPREAD_IN = 6.0;
    private static final double FORCE_MAX_SPREAD_DEG = 8.0;
    private boolean forcePending = false;
    private double forceStart = 0, lastForceStamp = Double.NaN;
    /** {errX, errY, errHeading (NaN = this frame had no heading)} */
    private final ArrayDeque<double[]> forceFrames = new ArrayDeque<>();
    private String forceStatus = "-";
    private int outlierFrames = 0;

    // for telemetry
    private List<TagObservation> lastTags;
    private HiveTilt lastRedTilt, lastBlueTilt;
    private double lastVisionError = Double.NaN;
    // ---- NO TURRET TeleOps (FixedTurret): gamepad1 SQUARE held = the robot turns itself to aim ----
    /** Turn power per degree the robot is off the goal. */
    private static final double ROBOT_AIM_KP = 0.02;
    /** Most turn power the aim assist uses. */
    private static final double ROBOT_AIM_MAX_TURN = 0.5;
    /** Closer than this (deg) = aimed, no turning. */
    private static final double ROBOT_AIM_TOLERANCE_DEG = 1.0;
    /** How far the robot still has to turn to aim (+ = left), from the last loop. NaN = unknown. */
    private double robotAimDeg = Double.NaN;

    /** True for the NO TURRET TeleOps: the launcher is fixed, so the robot aims. */
    protected boolean robotAims() {
        return turret instanceof FixedTurret;
    }

    /** The turret this TeleOp drives. Axon servo here; the MOTOR TURRET TeleOps return a MotorTurret. */
    protected TurretDrive createTurret() {
        return new AryanAxonTurret(hardwareMap);
    }

    @Override
    public void runOpMode() {
        turret = createTurret(); // ZEROES the turret here: it must face the FRONT at INIT
        // TELEOP-ONLY turret tuning (the Autos keep the shared AxonTurretController gains): it was wobbling when it
        // should be still - a 0.5 deg band is about the size of the encoder noise, and every correction is at least
        // the servo's dead-zone push (0.073), so it hunted back and forth. Rest inside 1 deg, don't restart until 2 deg
        // off, and softer / smoother damping.
        if (turret instanceof AryanAxonTurret && useTeleOpTurretTweaks()) { // servo only; motor turret = Nandu's PIDF
            AryanAxonTurret axon = (AryanAxonTurret) turret;
            axon.toleranceDegOverride = TELEOP_TURRET_TOLERANCE_DEG;
            axon.restExitDeg = TELEOP_TURRET_REST_EXIT_DEG;
            axon.kdOverride = TELEOP_TURRET_KD;
            axon.errorRateSmoothing = TELEOP_TURRET_D_SMOOTHING;
        }
        initMechanisms();

        telemetry.addLine("Calibrating Pinpoint - keep the robot STILL");
        telemetry.update();
        follower = Constants.create(hardwareMap);
        // AFTER Constants.create and launcher.init: both switch the hubs to AUTO caching, this switches them to MANUAL.
        BulkReader bulk = new BulkReader(hardwareMap);

        if (odometryOnly()) {
            limelightOn = false; // never turned on
            follower.setPose(odometryStartPose());
            localized = true;
            odoResetStatus = "starting pose set at INIT";
        } else {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(HiveTagGeometry.APRILTAG_PIPELINE);
            limelight.start();
            Pose fromAuto = RobotHandoff.load(blueAlliance());
            if (fromAuto != null) { // straight from the auto: no need to search, the camera only corrects it
                handoffStatus = String.format(java.util.Locale.US, "started at the AUTO's end pose (%.1f, %.1f) %.0f°, %.0f s old",
                        fromAuto.x(), fromAuto.y(), Math.toDegrees(fromAuto.heading()), RobotHandoff.ageSec());
                follower.setPose(fromAuto);
                localized = true;
            }
        }

        // Localize during INIT too, so the robot can already be located when START is pressed.
        while (opModeInInit()) {
            bulk.update();
            Pose pose = updatePose();
            updateVision(pose);
            turret.update();
            telemetry.addLine("Turret was ZEROED at INIT: it must have been facing FRONT (else re-INIT,");
            telemetry.addLine("or after START face it front and click gamepad2 RIGHT STICK).");
            telemetry.addData("TURRET ZERO", turret.zeroStatus());
            addTelemetry(follower.pose(), Double.NaN, true);
            telemetry.update();
        }

        RobotHandoff.clear(); // the robot drives from here on
        boolean autoAim = true;
        while (opModeIsActive()) {
            updateLoopTime();
            bulk.update(); // FIRST: one fresh read of every hub's encoders / velocities this loop
            turret.update(); // Axon encoder (analog, from this loop's bulk read)
            lowestBattery = Math.min(lowestBattery, launcher.batteryVoltage());

            double fwd = -gamepad1.left_stick_y, strafe = -gamepad1.left_stick_x;
            double gain = driveGain(Math.hypot(fwd, strafe));
            double turn = turnCurve(-gamepad1.right_stick_x);
            if (robotAims() && gamepad1.square && !Double.isNaN(robotAimDeg)) { // NO TURRET: robot aims itself
                turn = Math.abs(robotAimDeg) <= ROBOT_AIM_TOLERANCE_DEG ? 0
                        : Math.max(-ROBOT_AIM_MAX_TURN, Math.min(ROBOT_AIM_MAX_TURN, ROBOT_AIM_KP * robotAimDeg));
            }
            double driveF = fwd * gain, driveS = strafe * gain;
            boolean sticks = driveF != 0 || driveS != 0 || turn != 0;
            if (!robotAims()) updateSpotDrive(sticks);
            if (spotDriving || sticks) {
                positionLock.release();
            } else { // no drive input: DEFENSE - stay locked on this spot and push back if pushed
                Pose at = follower.pose();
                Velocity vel = follower.velocity();
                positionLock.update(clock.seconds(), at.x(), at.y(), at.heading(), vel.vx, vel.vy, vel.omega);
                driveF = positionLock.forward();
                driveS = positionLock.strafe();
                turn = positionLock.turn();
            }
            if (!spotDriving) follower.manual(driveF, driveS, turn); // else Pedro is following the path to the spot

            Pose pose = updatePose();
            updateVision(pose);
            pose = follower.pose();

            if (gamepad2.aWasPressed()) autoAim = !autoAim;
            if (odometryOnly() && gamepad1.circleWasPressed()) odometryStartReset(); // robot is at the start pose
            if (gamepad2.xWasPressed() && !odometryOnly()) {
                limelightOn = !limelightOn;
                forcePending = false;
                lockFrames.clear();
            }
            if (gamepad2.bWasPressed() && !odometryOnly()) relocalize();
            if (gamepad2.yWasPressed()) odometryCornerReset();
            if (gamepad2.leftStickButtonWasPressed()) shootOnMove = !shootOnMove;
            if (localized) {
                goal.update(pose.y());
                shot.update(pose, follower.velocity(), goalX(goal.aimingTop()), goalY(goal.aimingTop()), shootOnMove); // virtual goal
            }
            if (gamepad2.dpadLeftWasPressed() && limelightOn) {
                forcePending = true;
                forceStart = clock.seconds();
                forceFrames.clear();
                forceStatus = "looking for a tag...";
            }
            // ---- TURRET FAILSAFE (gamepad2) ----
            // LB = 0 deg (front), RB = 90 deg (left): go there and hold; A resumes auto aim
            if (gamepad2.leftBumperWasPressed()) {
                autoAim = false;
                turretHome = true;
                holdDeg = TURRET_POSITION_LB;
            }
            if (gamepad2.rightBumperWasPressed()) {
                autoAim = false;
                turretHome = true;
                holdDeg = TURRET_POSITION_RB;
            }
            if (gamepad2.rightStickButtonWasPressed()) { // "it's pointing at the FRONT now": the ONLY encoder reset
                turret.requestZero();
                autoAim = false;
                turretHome = true;               // then hold here (= the new 0) until A
                holdDeg = 0;
            }
            if (autoAim) turretHome = false;
            double gp2Stick = -gamepad2.left_stick_x; // stick left = counter-clockwise (+)
            boolean override = Math.abs(gp2Stick) > TURRET_OVERRIDE_DEADBAND;

            double targetDeg = Double.NaN;
            if (turret.serviceZero()) {
                // Re-zero in progress: power is 0.
                targetDeg = Double.NaN;
                stillDeg = Double.NaN;
            } else if (override) {
                // Manual override beats everything (auto aim, homing) while the stick is held. Limits still apply.
                turret.manual(gp2Stick);
                turretHome = false;
                stillDeg = Double.NaN;
            } else if (turretHome) {
                targetDeg = turret.holdDeg(holdDeg);
            } else if (autoAim && localized) {
                targetDeg = turret.aimAt(pose.x(), pose.y(), pose.heading(), shot.aimX(), shot.aimY());
                stillDeg = Double.NaN;
            } else {
                // Auto aim off, or not localized yet: hold where it is (a CR servo at power 0 does not hold)
                if (Double.isNaN(stillDeg)) stillDeg = turret.angleDeg();
                targetDeg = turret.holdDeg(stillDeg);
            }
            if (turretHome) stillDeg = Double.NaN;
            robotAimDeg = robotAims() && autoAim && localized ? targetDeg : Double.NaN; // FixedTurret: turn still needed

            boolean turretReady = Double.isNaN(targetDeg)
                    || Math.abs(targetDeg - turret.angleDeg()) <= ShotGate.TURRET_TOLERANCE_DEG;
            updateMechanisms(pose, turretReady, autoAim && localized);

            addTelemetry(pose, targetDeg, autoAim);
            telemetry.update();
        }

        turret.stop();
        launcher.stopMotors();
        // Flywheel's settings are static: put the normal boost back so the next OpMode doesn't inherit long range
        Flywheel.BOOST_BELOW_FRACTION = NORMAL_BOOST_BELOW;
        Flywheel.BOOST_EXIT_FRACTION = NORMAL_BOOST_EXIT;
        intake.setPower(0);
        transfer.setPower(0);
        if (limelight != null) limelight.stop();
    }

    // ======================= INTAKE / TRANSFER / LAUNCHER =======================
    private void initMechanisms() {
        intake = hardwareMap.dcMotor.get("intakeMotor");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        transfer = hardwareMap.dcMotor.get("transferMotor");
        flowerServo = hardwareMap.get(Servo.class, "flowerServo"); // not moved until START
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);

        launcher.init(hardwareMap); // "launchMotor", direction from LauncherConstants
        launcher.setVoltageCompensation(launcherVoltageCompensation());
        launcher.stopMotors();
        launcherReady = true;
    }

    private double shotDistanceIn = Double.NaN;
    private double launchTargetTps = FlywheelSpeedTable.DEFAULT_TPS;

    private void updateMechanisms(Pose pose, boolean turretReady, boolean aiming) {
        // Flower ramp: hold left bumper = down, otherwise up
        flowerServo.setPosition(gamepad1.left_bumper ? RAMP_DOWN : RAMP_UP);

        // Intake (REV PS4 gamepad): right rear M button (programmed to copy CROSS) / CROSS = on/off, R1 = reverse
        if (gamepad1.crossWasPressed()) intakeOn = !intakeOn;
        if (gamepad1.rightBumperWasPressed()) intakeDirection = -intakeDirection; // reverse intake
        intake.setPower(intakeOn ? intakeDirection * INTAKE_POWER : 0);

        // Transfer: up while shooting (once the launcher and turret are ready); otherwise always backward
        boolean atSpeed = Math.abs(launcher.getTicksPerSec() - launchTargetTps) <= ShotGate.SPEED_TOLERANCE * launchTargetTps;
        boolean shooting = shotGate.update(clock.seconds(), gamepad1.left_trigger > TRIGGER_DOWN, atSpeed && turretReady);
        if (aiming && shotGate.shouldRumble(clock.seconds())) gamepad1.rumble(150);
        if (gamepad1.triangleWasPressed()) fullTransfer = !fullTransfer; // slow launch mode (0.5)
        double feedPower = fullTransfer ? TRANSFER_FEED_FULL : TRANSFER_FEED_SLOW;
        double wheel = launcher.getTicksPerSec();
        if (shooting && !wasShooting) lowestWhileShootingTps = Double.NaN; // new burst
        wasShooting = shooting;
        if (shooting) {
            lowestWhileShootingTps = Double.isNaN(lowestWhileShootingTps) ? wheel : Math.min(lowestWhileShootingTps, wheel);
            transfer.setPower(feedPower);
        } else {
            transfer.setPower(TRANSFER_DOWN_POWER); // always backward unless shooting
        }

        // Launcher: speed from the turret-to-cell distance, the whole match
        if (localized) {
            shotDistanceIn = shot.distanceIn(); // turret to the (virtual, if moving) goal
        } else {
            shotDistanceIn = Double.NaN;
        }
        // gamepad2: BACK = AUTO <-> MANUAL, dpad right = next preset (MANUAL), dpad up/down = manual speed / auto trim
        if (gamepad2.backWasPressed()) manualSpeed = !manualSpeed;
        if (gamepad2.dpadRightWasPressed()) {
            if (manualSpeed) presetIndex = (presetIndex + 1) % PRESET_TPS.length;
            manualTps = PRESET_TPS[presetIndex];
            manualSpeed = true;
        }
        if (gamepad2.dpadUpWasPressed()) {
            if (manualSpeed) manualTps += MANUAL_STEP_TPS;
            else speedTrim += TRIM_STEP;
        }
        if (gamepad2.dpadDownWasPressed()) {
            if (manualSpeed) manualTps = Math.max(0, manualTps - MANUAL_STEP_TPS);
            else speedTrim = Math.max(0.5, speedTrim - TRIM_STEP);
        }
        // LONG RANGE (auto speed only, past ~60 in): harder kP so the wheel recovers between balls, plus a small speed bump
        if (Double.isNaN(shotDistanceIn) || manualSpeed) longRange = false;
        else if (!longRange && shotDistanceIn > LONG_RANGE_IN) longRange = true;
        else if (longRange && shotDistanceIn < LONG_RANGE_IN - LONG_RANGE_HYSTERESIS_IN) longRange = false;
        Flywheel.KP = longRange ? Math.max(LONG_RANGE_KP, KP_OPTIONS[kpIndex]) : KP_OPTIONS[kpIndex];
        Flywheel.BOOST_BELOW_FRACTION = longRange ? LONG_RANGE_BOOST_BELOW : NORMAL_BOOST_BELOW;
        Flywheel.BOOST_EXIT_FRACTION = longRange ? LONG_RANGE_BOOST_EXIT : NORMAL_BOOST_EXIT;
        launchTargetTps = manualSpeed ? FlywheelSpeedTable.SPEED_SCALE * LAUNCH_SCALE * LAUNCH_EXTRA_SCALE * manualTps
                : LAUNCH_SCALE * LAUNCH_EXTRA_SCALE * speedTrim * (longRange ? LONG_RANGE_SPEED_SCALE : 1.0)
                        * FlywheelSpeedTable.velocityFor(shotDistanceIn);
        launcher.setMotorRPM(Flywheel.ticksPerSecToRpm(launchTargetTps)); // must run every loop
    }

    private void addMechanismTelemetry() {
        double v = launcher.getTicksPerSec();
        boolean atSpeed = Math.abs(v - launchTargetTps) <= LauncherConstants.VELOCITY_TOLERANCE * launchTargetTps;
        telemetry.addLine();
        telemetry.addData("Launcher", "%s  target %.0f  actual %.0f ticks/s  (%s)",
                launcher.isBoosting() ? "BOOST" : atSpeed ? "READY" : "spinning up",
                launchTargetTps, v, manualSpeed ? "MANUAL" : "AUTO from distance");
        telemetry.addData("Launcher kP", "%.4f%s", Flywheel.KP,
                longRange ? String.format(java.util.Locale.US,
                        "  LONG RANGE (> %.0f in): kP >= %.4f, speed x%.2f, boost below -%.0f%% until -%.1f%%",
                        LONG_RANGE_IN, LONG_RANGE_KP, LONG_RANGE_SPEED_SCALE, 100 * LONG_RANGE_BOOST_BELOW,
                        100 * LONG_RANGE_BOOST_EXIT) : "");
        telemetry.addData("Launcher RPM", "%.0f / %.0f   power %.2f   battery %.1f V", launcher.getRPM(),
                Flywheel.ticksPerSecToRpm(launchTargetTps), launcher.lastPower(), launcher.batteryVoltage());
        telemetry.addData("Shot distance", Double.isNaN(shotDistanceIn) ? "not localized - using wall speed"
                : String.format("%.1f in", shotDistanceIn));
        telemetry.addData("Flower ramp (gp1 L1)", gamepad1.left_bumper ? "DOWN" : "up");
        telemetry.addData("Intake (gp1 rear / CROSS, R1 reverse)", intakeOn ? (intakeDirection > 0 ? "IN" : "OUT") : "off");
        telemetry.addData("Transfer (gp1 L2 = shoot)", wasShooting ? "FEEDING UP" : "backward");
        telemetry.addData("Shoot on move (gp2 L-stick click)", "%s  speed %.0f in/s  lead %.1f in  flight %.2f s",
                shootOnMove ? "ON" : "OFF", shot.speedInS(), shot.leadIn(), shot.flightSec());
        telemetry.addData("Slow launch (gp1 TRIANGLE)", fullTransfer ? "off (feed 0.8)" : "ON (feed 0.5)");
        telemetry.addData("Lowest wheel speed while shooting", Double.isNaN(lowestWhileShootingTps) ? "-"
                : String.format("%.0f ticks/s (%.0f%% of target)", lowestWhileShootingTps,
                100 * lowestWhileShootingTps / launchTargetTps));
    }

    // ======================= ODOMETRY =======================
    private Pose updatePose() {
        follower.update();
        Pose pose = follower.pose();
        double now = clock.seconds();
        poseHistory.addLast(new double[]{now, pose.x(), pose.y(), pose.heading()});
        while (now - poseHistory.peekFirst()[0] > POSE_HISTORY_SEC) poseHistory.removeFirst();
        turret.updateHeading(pose.heading());
        return pose;
    }

    /** Closest recorded pose to a past time: {time, x, y, heading}. */
    private double[] poseAt(double time) {
        double[] best = poseHistory.peekLast();
        for (double[] p : poseHistory) {
            if (Math.abs(p[0] - time) < Math.abs(best[0] - time)) best = p;
        }
        return best;
    }

    /** The pose was reset: the old spot to hold and a path being driven mean nothing any more. */
    private void poseJumped() {
        positionLock.release();
        if (spotDriving) stopSpotDrive("stopped: the pose was reset");
    }

    // ======================= DRIVE TO SHOOTING SPOT =======================
    private void updateSpotDrive(boolean sticks) {
        if (!gamepad1.square) {
            if (spotDriving) stopSpotDrive("stopped: SQUARE released");
            spotUsed = false;
            return;
        }
        if (spotDriving) {
            if (sticks) stopSpotDrive("stopped: stick moved");
            else if (!localized) stopSpotDrive("stopped: lost the position");
            else if (clock.seconds() - spotStart > SPOT_TIMEOUT_SEC) stopSpotDrive("gave up: took too long");
            else if (!follower.isBusy()) stopSpotDrive("ARRIVED");
            return;
        }
        if (spotUsed || sticks) return;
        spotUsed = true;
        boolean top = goal.aimingTop(); // the half the turret is aiming on
        Path path = localized ? SpotDriver.plan(follower.pose(), top) : null;
        if (path == null) {
            spotStatus = localized ? "NO CLEAR WAY - drive clear of the HIVE / FLOWER first" : "NOT LOCALIZED yet";
            gamepad1.rumbleBlips(3);
            return;
        }
        follower.follow(path);
        spotDriving = true;
        spotStart = clock.seconds();
        spotStatus = "driving to the " + (top ? "TOP" : "BOTTOM") + " spot";
    }

    /** The next loop goes back to the sticks, or to the position lock if they are not touched. */
    private void stopSpotDrive(String why) {
        spotDriving = false;
        spotStatus = why;
        positionLock.release();
    }

    /** Average and worst (of the last 2 s) loop time. */
    private void updateLoopTime() {
        double now = clock.seconds();
        if (!Double.isNaN(lastLoopTime)) {
            double ms = 1000 * (now - lastLoopTime);
            loopMs = loopMs == 0 ? ms : loopMs + 0.05 * (ms - loopMs);
            if (ms > worstLoopMs || now - worstLoopAt > 2) {
                worstLoopMs = ms;
                worstLoopAt = now;
            }
        }
        lastLoopTime = now;
    }

    private void relocalize() {
        localized = false;
        lockFrames.clear();
        outlierFrames = 0;
    }

    /** gamepad2 Y: the robot is pushed into the corner (see CORNER_POSE): set the odometry there. */
    private void odometryCornerReset() {
        follower.setPose(CORNER_POSE);
        poseJumped();
        turret.resetHeadingTracking(); // the pose jumped - don't read it as the robot moving
        poseHistory.clear();
        lockFrames.clear();
        forcePending = false;
        outlierFrames = 0;
        localized = true;              // aim from here; the Limelight (if on) keeps correcting it
        odoResetStatus = String.format(java.util.Locale.US, "DONE at %.1f s - set to (%.1f, %.1f) %s",
                clock.seconds(), CORNER_POSE.x(), CORNER_POSE.y(), blueAlliance() ? "(blue: bottom-right facing up)"
                        : "facing down");
    }

    // ======================= TURN FEEL =======================
    /** ODOMETRY ONLY, gamepad1 CIRCLE: the robot is at odometryStartPose() - set the odometry there. */
    private void odometryStartReset() {
        Pose start = odometryStartPose();
        follower.setPose(start);
        poseJumped();
        turret.resetHeadingTracking(); // the pose jumped - don't read it as the robot moving
        poseHistory.clear();
        localized = true;
        odoResetStatus = String.format(java.util.Locale.US, "gp1 CIRCLE: reset to START (%.1f, %.1f) %.0f° at %.1f s",
                start.x(), start.y(), Math.toDegrees(start.heading()), clock.seconds());
    }

    /** -1..1 stick -> -TURN_MAX..TURN_MAX: deadband removed smoothly, then stick^TURN_POWER (sign kept). */
    private static double turnCurve(double stick) {
        double a = Math.abs(stick);
        if (a < TURN_DEADBAND) return 0;
        double t = Math.min(1.0, (a - TURN_DEADBAND) / (1.0 - TURN_DEADBAND));
        return Math.signum(stick) * TURN_MAX * Math.pow(t, TURN_POWER);
    }

    /**
     * Multiplier for the left stick: curved speed / raw stick distance, so the stick's direction is kept and only its
     * size is curved. 0 inside the deadband.
     */
    private static double driveGain(double stickMag) {
        double m = Math.min(1.0, stickMag);
        if (m < DRIVE_DEADBAND) return 0;
        double t = (m - DRIVE_DEADBAND) / (1.0 - DRIVE_DEADBAND);
        double out = DRIVE_EXPO * t * t * t + (1.0 - DRIVE_EXPO) * t;
        return out / m;
    }

    // ======================= VISION =======================
    private void updateVision(Pose pose) {
        lastTags = null;
        if (!limelightOn) return; // gamepad2 X: odometry only
        if (forcePending && clock.seconds() - forceStart > FORCE_TIMEOUT_SEC) {
            forcePending = false;
            forceStatus = "FAILED - no usable tags, pose not changed";
        }
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_STALENESS_MS) return;
        if (Math.abs(turret.robotOmegaDeg()) > MAX_TURN_RATE_FOR_VISION_DEG) return;

        List<TagObservation> tags = HiveTagGeometry.readTags(result, blueAlliance());
        tags.removeIf(t -> t.rangeIn > MAX_TAG_RANGE_IN);
        lastTags = tags;
        if (tags.isEmpty()) {
            lockStatus = "no tags";
            return;
        }
        lastRedTilt = HiveTagGeometry.measureHive(tags, Hive.RED);
        lastBlueTilt = HiveTagGeometry.measureHive(tags, Hive.BLUE);

        // Odometry pose when the frame was captured (the robot may have moved since)
        double ageSec = (result.getCaptureLatency() + result.getTargetingLatency() + result.getStaleness()) / 1000.0;
        double[] then = poseAt(clock.seconds() - ageSec);
        double visionHeading = HiveTagGeometry.headingFromTagPair(tags);

        if (forcePending) {
            force(tags, visionHeading, then, pose, result.getTimestamp());
        } else if (!localized) {
            tryLock(tags, visionHeading, then);
        } else if (visionCorrection) {
            correct(tags, visionHeading, then, pose);
        }
    }

    /**
     * First fix. The robot heading is unknown, so: (1) average the heading from frames that see 2+ tags on a cell,
     * then (2) use that heading to place the robot from every frame and average the positions. Frames are stored as
     * "field = odometry rotated by dTheta, then shifted", so the robot may move while this happens.
     */
    private void tryLock(List<TagObservation> tags, double visionHeading, double[] then) {
        double now = clock.seconds();
        double dTheta = Double.isNaN(visionHeading) ? Double.NaN : HiveTagGeometry.normalizeAngle(visionHeading - then[3]);
        lockFrames.addLast(new LockFrame(now, then, tags, lastRedTilt, lastBlueTilt, dTheta));
        while (!lockFrames.isEmpty() && now - lockFrames.peekFirst().time > LOCK_WINDOW_SEC) lockFrames.removeFirst();

        // (1) heading offset: circular mean, then keep only frames close to it
        double sumSin = 0, sumCos = 0;
        int headingFrames = 0;
        for (LockFrame f : lockFrames) {
            if (Double.isNaN(f.dTheta)) continue;
            sumSin += Math.sin(f.dTheta);
            sumCos += Math.cos(f.dTheta);
            headingFrames++;
        }
        if (headingFrames < HEADING_SAMPLES) {
            lockStatus = String.format("heading %d/%d (need 2+ tags on one cell)", headingFrames, HEADING_SAMPLES);
            return;
        }
        double roughTheta = Math.atan2(sumSin, sumCos);
        sumSin = 0;
        sumCos = 0;
        int kept = 0;
        for (LockFrame f : lockFrames) {
            if (Double.isNaN(f.dTheta)) continue;
            if (Math.abs(HiveTagGeometry.normalizeAngle(f.dTheta - roughTheta)) > Math.toRadians(HEADING_MAX_SPREAD_DEG)) continue;
            sumSin += Math.sin(f.dTheta);
            sumCos += Math.cos(f.dTheta);
            kept++;
        }
        if (kept < HEADING_SAMPLES) {
            lockStatus = String.format("heading noisy (%d/%d agree)", kept, HEADING_SAMPLES);
            return;
        }
        double meanTheta = Math.atan2(sumSin, sumCos);
        double c = Math.cos(meanTheta), sn = Math.sin(meanTheta);

        // (2) translation from every frame using that heading
        double[][] shifts = new double[lockFrames.size()][];
        int n = 0;
        double sumX = 0, sumY = 0;
        for (LockFrame f : lockFrames) {
            double[] xy = estimateXY(f.tags, f.red, f.blue, f.then[3] + meanTheta);
            if (xy == null) continue;
            double tx = xy[0] - (f.then[1] * c - f.then[2] * sn);
            double ty = xy[1] - (f.then[1] * sn + f.then[2] * c);
            shifts[n++] = new double[]{tx, ty};
            sumX += tx;
            sumY += ty;
        }
        if (n < LOCK_SAMPLES) {
            lockStatus = String.format("position %d/%d", n, LOCK_SAMPLES);
            return;
        }
        double meanX = sumX / n, meanY = sumY / n;
        double keptX = 0, keptY = 0;
        int keptN = 0;
        for (int i = 0; i < n; i++) {
            if (Math.hypot(shifts[i][0] - meanX, shifts[i][1] - meanY) > LOCK_MAX_SPREAD_IN) continue;
            keptX += shifts[i][0];
            keptY += shifts[i][1];
            keptN++;
        }
        if (keptN < LOCK_SAMPLES) {
            lockStatus = String.format("position noisy (%d/%d agree)", keptN, LOCK_SAMPLES);
            return;
        }
        double tx = keptX / keptN, ty = keptY / keptN;

        // Apply the averaged transform to the CURRENT odometry pose
        Pose now0 = follower.pose();
        follower.setPose(new Pose(
                tx + now0.x() * c - now0.y() * sn,
                ty + now0.x() * sn + now0.y() * c,
                HiveTagGeometry.normalizeAngle(now0.heading() + meanTheta)));
        poseJumped();
        poseHistory.clear();
        lockFrames.clear();
        localized = true;
        turret.resetHeadingTracking(); // the heading jumped - don't read it as the robot spinning
        outlierFrames = 0;
    }

    /**
     * Force update: average FORCE_FRAMES separate frames and set the pose outright, however far off it was. Heading is
     * only changed when 2+ tags on one cell are seen; with one tag X/Y are set using the current heading. Before the
     * first lock the heading is unknown, so there a frame needs a heading to count.
     */
    private void force(List<TagObservation> tags, double visionHeading, double[] then, Pose current, double stamp) {
        if (stamp == lastForceStamp) return; // same camera frame as last loop
        lastForceStamp = stamp;
        boolean hasHeading = !Double.isNaN(visionHeading);
        if (!localized && !hasHeading) {
            forceStatus = "need 2+ tags on one cell (not localized yet)";
            return;
        }
        double[] xy = estimateXY(tags, lastRedTilt, lastBlueTilt, hasHeading ? visionHeading : then[3]);
        if (xy == null) return;
        forceFrames.addLast(new double[]{xy[0] - then[1], xy[1] - then[2],
                hasHeading ? HiveTagGeometry.normalizeAngle(visionHeading - then[3]) : Double.NaN});
        forceStatus = String.format("collecting %d/%d", forceFrames.size(), FORCE_FRAMES);
        if (forceFrames.size() < FORCE_FRAMES) return;

        forcePending = false;
        double dx = 0, dy = 0, sumSin = 0, sumCos = 0;
        int headings = 0;
        for (double[] f : forceFrames) {
            dx += f[0] / FORCE_FRAMES;
            dy += f[1] / FORCE_FRAMES;
            if (Double.isNaN(f[2])) continue;
            sumSin += Math.sin(f[2]);
            sumCos += Math.cos(f[2]);
            headings++;
        }
        double dHeading = headings > 0 ? Math.atan2(sumSin, sumCos) : 0;
        for (double[] f : forceFrames) {
            boolean headingOff = !Double.isNaN(f[2]) && Math.abs(HiveTagGeometry.normalizeAngle(f[2] - dHeading))
                    > Math.toRadians(FORCE_MAX_SPREAD_DEG);
            if (headingOff || Math.hypot(f[0] - dx, f[1] - dy) > FORCE_MAX_SPREAD_IN) {
                forceStatus = "FAILED - frames disagree, stop the robot and press again";
                return;
            }
        }
        follower.setPose(new Pose(current.x() + dx, current.y() + dy,
                HiveTagGeometry.normalizeAngle(current.heading() + dHeading)));
        poseJumped();
        turret.resetHeadingTracking(); // the pose jumped - don't read it as the robot moving
        poseHistory.clear();
        lockFrames.clear();
        outlierFrames = 0;
        localized = true;
        forceStatus = String.format("DONE - moved %.1f in, heading %s", Math.hypot(dx, dy),
                headings > 0 ? String.format("%+.1f\u00b0", Math.toDegrees(dHeading)) : "unchanged (no tag pair)");
    }

    /** Once localized: nudge the pose toward vision, measured against where the robot was when the photo was taken. */
    private void correct(List<TagObservation> tags, double visionHeading, double[] then, Pose current) {
        double[] xy = estimateXY(tags, lastRedTilt, lastBlueTilt, then[3]);
        if (xy == null) return;
        double errX = xy[0] - then[1];
        double errY = xy[1] - then[2];
        lastVisionError = Math.hypot(errX, errY);

        if (lastVisionError > MAX_JUMP_IN) {
            if (++outlierFrames >= RELOCK_AFTER_FRAMES) relocalize();
            return;
        }
        outlierFrames = 0;

        double dHeading = 0;
        if (!Double.isNaN(visionHeading)) {
            double errH = HiveTagGeometry.normalizeAngle(visionHeading - then[3]);
            if (Math.abs(errH) < Math.toRadians(15)) dHeading = HEADING_GAIN * errH;
        }
        double dx = XY_GAIN * errX, dy = XY_GAIN * errY;
        follower.setPose(new Pose(current.x() + dx, current.y() + dy,
                HiveTagGeometry.normalizeAngle(current.heading() + dHeading)));
        positionLock.shift(dx, dy, dHeading); // a correction is not a push
        turret.noteHeadingShift(dHeading); // a correction is not the robot turning
        for (double[] p : poseHistory) { // keep the history in the same frame as the corrected pose
            p[1] += dx;
            p[2] += dy;
            p[3] += dHeading;
        }
    }

    /** Range-weighted robot X/Y implied by every visible tag, using each HIVE's measured (or snapped) tilt. */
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

    // ======================= TELEMETRY =======================
    private void addTelemetry(Pose pose, double targetDeg, boolean autoAim) {
        // 1. LIMELIGHT on/off   2. LAUNCH SPEED   3. LAUNCH MODE   4. TURRET
        telemetry.addData("1 LIMELIGHT (gp2 X)", limelightOn
                ? "ON  " + (localized ? "localized" : "searching: " + lockStatus)
                : "OFF - odometry only");
        double wheelNow = launcherReady ? launcher.getTicksPerSec() : 0;
        telemetry.addData("2 LAUNCH SPEED", manualSpeed
                ? String.format(java.util.Locale.US, "%.0f ticks/s  (preset %d: %.0f | manual %.0f)   actual %.0f",
                        launchTargetTps, presetIndex + 1, PRESET_TPS[presetIndex], manualTps, wheelNow)
                : String.format(java.util.Locale.US, "%.0f ticks/s  (auto, trim x%.2f)   actual %.0f",
                        launchTargetTps, speedTrim, wheelNow));
        telemetry.addData("3 LAUNCH MODE (gp2 BACK)", manualSpeed
                ? "MANUAL - dpad right = next preset, dpad U/D = +/-25" : "AUTO from distance - dpad U/D = trim +/-2%");
        boolean overrideNow = Math.abs(gamepad2.left_stick_x) > TURRET_OVERRIDE_DEADBAND;
        telemetry.addData("4 TURRET", "%+.1f°  %s  (gp2: L-stick manual, A auto aim, LB 0°, RB 90°, R-click re-zero)",
                turret.angleDeg(), overrideNow ? "MANUAL"
                        : turretHome ? String.format(java.util.Locale.US, "HOLD %.0f°", holdDeg)
                        : autoAim ? (localized ? "AUTO AIM" : "waiting to be localized") : "holding");
        telemetry.addData("5 DEFENSE (auto, sticks released)", positionLock.status());
        telemetry.addData("6 SHOT (gp1 L2)", shotGate.status());
        telemetry.addData("7 DRIVE TO SPOT (gp1 SQUARE)", spotStatus);
        telemetry.addData("8 LOOP TIME", "%.0f ms, worst %.0f ms%s", loopMs, worstLoopMs,
                loopMs > SLOW_LOOP_MS ? "  SLOW: defense may shake" : "");
        telemetry.addData("Start pose", handoffStatus);
        telemetry.addData("ODO POSE", "x %.1f  y %.1f  heading %.1f°", pose.x(), pose.y(),
                Math.toDegrees(pose.heading()));
        telemetry.addData("Odometry corner reset (gp2 Y)", odoResetStatus);
        telemetry.addLine("gp1 (REV): sticks drive | L2 shoot | SQUARE drive to spot | right rear / CROSS intake | R1 reverse intake | TRIANGLE slow launch | L1 ramp");
        telemetry.addLine("gp2: X limelight | dpad L force LL | B re-localize | Y odo corner | BACK auto/manual speed | "
                + "dpad R preset | dpad U/D speed | L-click shoot on move");
        if (launcherReady && opModeIsActive()) addMechanismTelemetry();
        telemetry.addData("Localization", localized ? "LOCALIZED" : "SEARCHING: " + lockStatus);
        telemetry.addData("Robot", "(%.1f, %.1f) %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Tags seen", lastTags == null ? 0 : lastTags.size());
        telemetry.addData("Force update (gp2 dpad left)", forceStatus);
        telemetry.addData("Vision correction", visionCorrection
                ? (Double.isNaN(lastVisionError) ? "on" : String.format("on, last error %.1f in", lastVisionError))
                : "off");
        addTiltTelemetry(lastRedTilt);
        addTiltTelemetry(lastBlueTilt);
        telemetry.addLine();
        boolean override = Math.abs(gamepad2.left_stick_x) > TURRET_OVERRIDE_DEADBAND;
        telemetry.addData("Turret mode", override ? "MANUAL OVERRIDE (gp2 stick)"
                : turretHome ? String.format("HOLD AT %.0f° (gp2 A = back to auto aim)", holdDeg)
                : autoAim ? (localized ? "auto aim" : "holding - waiting to be localized") : "holding where it is");
        telemetry.addData("Turret zero (gp2 R-stick click)", turret.zeroStatus());
        telemetry.addData("Turret power", "%+.2f   robot turn %.0f°/s   lowest battery %s", turret.power(),
                turret.robotOmegaDeg(), Double.isInfinite(lowestBattery) ? "-" : String.format("%.1f V", lowestBattery));
        telemetry.addData("Aiming at", "%s cell", goal.aimingTop() ? "TOP" : "BOTTOM");
        double cur = turret.angleDeg();
        telemetry.addData("Turret", "%.1f°  (stops %.0f .. %.0f)", cur, turret.minDeg(), turret.maxDeg());
        if (!Double.isNaN(targetDeg)) {
            telemetry.addData("Turret target", "%.1f°  error %+.1f°", targetDeg, targetDeg - cur);
        }
    }

    private void addTiltTelemetry(HiveTilt tilt) {
        if (tilt == null || tilt.tagCount == 0) return;
        telemetry.addData(tilt.hive + " HIVE", "%s (%.1f°, %d tags)", tilt.state.label, tilt.tiltDeg, tilt.tagCount);
    }
}
