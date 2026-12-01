package org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.FlywheelSpeedTable;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.LauncherConstants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.advanced.Flywheel;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.biobuzz.util.BulkReader;

/**
 * BIOBUZZ TELEOP - TURRET FIX (RED): the full BioBuzzTeleOp controls (drive, intake, transfer, flower ramp, launcher,
 * gamepad2 turret failsafe) with the turretFix turret and pose:
 *   - pose = Pinpoint through Pedro's Kalman filter, Limelight X/Y blended in (TurretFixVision; heading = gyro only)
 *   - turret = odometry aim at the red HIVE cell for the robot's half (TurretFixAim), TurretFixPidf, same limits
 *
 * START POSE: the pose the Auto ended at (TurretFixPoseStore - the Auto must save it). If there is none, the fixed
 * start spot TurretFixOdoAim.START (28.9, 133.5) facing the audience: put the robot there before INIT.
 * TURRET ZERO: after an Auto that saved its pose the turret encoder is KEPT (the Auto zeroed it facing front), so the
 * turret may be anywhere at INIT. Without an Auto pose it is zeroed at INIT: turret must face the robot FRONT.
 *
 * gamepad1 (driver)
 *   left stick / right stick X - drive (robot-centric) / turn        RIGHT BUMPER (hold) - slow mode
 *   LEFT TRIGGER (hold)  - SHOOT: transfer feeds up into the launcher
 *   RIGHT TRIGGER        - intake on / off            Y - flip intake direction
 *   LEFT BUMPER (hold)   - flower ramp DOWN (otherwise up)
 *   DPAD UP              - transfer feed speed slow <-> full
 *   DPAD DOWN            - launcher kP 0.001 -> 0.0012 -> 0.0015 -> 0.00162 -> 0.0018
 *   B / A / X            - launcher FIXED speed 1555 / 1605 / 1505 ticks/s (same button again = auto from distance)
 *   DPAD LEFT / RIGHT    - turn the turret by hand while auto aim is OFF (left = counter-clockwise)
 *
 * gamepad2 (operator)
 *   A          - auto aim on / off (off = turret holds where it is; gamepad1 dpad left/right moves it)
 *   X          - Limelight corrections on / off (the Pinpoint keeps tracking)
 *   B          - reset the pose to the fixed start spot (put the robot there first)
 *   Y          - turret to 0 (front) and hold; A = back to auto aim
 *   BACK       - "the turret points at the FRONT right now": makes this 0 and holds (fixes a slipped encoder)
 *   left stick X (hold) - MANUAL turret override, beats everything; limits still apply
 *   DPAD UP / DOWN      - launcher speed trim +/- 2%
 */
@TeleOp(name = "BioBuzz TeleOp - Turret Fix (Red)", group = "BioBuzz")
public class TurretFixTeleOp extends LinearOpMode {

    // ======================= DRIVE FEEL (same as BioBuzzTeleOp) =======================
    private static final double SLOW_SCALE = 0.4;
    private static final double TURN_POWER = 3.0, TURN_MAX = 0.9, TURN_DEADBAND = 0.05;
    private static final double DRIVE_EXPO = 0.4, DRIVE_DEADBAND = 0.05;

    // ======================= TURRET =======================
    /** Turret stops correcting inside this many ticks (1 tick = 0.9 deg). Raise to 2 if it buzzes at rest. */
    public static final double AIM_TOLERANCE_TICKS = 1.0;
    /** Power for hand control (gamepad2 stick at full / gamepad1 dpad). */
    public static final double MANUAL_POWER = 0.3;
    private static final double OVERRIDE_DEADBAND = 0.15;

    // ======================= INTAKE / TRANSFER / LAUNCHER (same as BioBuzzTeleOp) =======================
    private static final double INTAKE_POWER = 1.0;
    private static final double TRANSFER_FEED_SLOW = -0.6, TRANSFER_FEED_FULL = -0.8;
    private static final double TRANSFER_DOWN_POWER = 0.5;
    private static final double RAMP_UP = 0.730, RAMP_DOWN = 0.140;
    private static final double TRIGGER_DOWN = 0.5;
    private static final double FIXED_B_TPS = 1555, FIXED_A_TPS = 1605, FIXED_X_TPS = 1505;
    private static final double TRIM_STEP = 0.02;
    private static final double[] KP_OPTIONS = {0.001, 0.0012, 0.0015, 0.00162, 0.0018};

    private DcMotor intake, transfer;
    private Servo flowerServo;
    private final Flywheel launcher = new Flywheel();
    private boolean fullTransfer = true, intakeOn = false, rightTriggerWasDown = false, wasShooting = false;
    private double intakeDirection = 1, speedTrim = 1.0, fixedTps = Double.NaN;
    private double lowestWhileShootingTps = Double.NaN, launchTargetTps = FlywheelSpeedTable.DEFAULT_TPS;
    private int kpIndex = 3;

    // ======================= STATE =======================
    private DcMotorEx turret;
    private final TurretFixPidf pid = new TurretFixPidf();
    private TurretFixVision vision;
    private TurretFixAim aim;
    private Follower follower;
    private boolean autoAim = true, turretHome = false;
    /** Ticks to hold while auto aim is off and nobody is turning it (NaN = take the current position). */
    private double holdTicks = Double.NaN;
    private String turretMode = "AUTO AIM";
    private String startSource;

    @Override
    public void runOpMode() {
        // Start pose: from the Auto if it saved one, else the fixed start spot
        Pose autoPose = TurretFixPoseStore.take();
        Pose start = autoPose != null ? autoPose : TurretFixOdoAim.START;
        startSource = autoPose != null ? "AUTO end pose" : "fixed start spot";

        turret = hardwareMap.get(DcMotorEx.class, TurretConstants.TURRET_MOTOR_NAME);
        turret.setDirection(TurretConstants.TURRET_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (autoPose == null) turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); // turret must face FRONT
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setPower(0);
        pid.tolerance = AIM_TOLERANCE_TICKS;

        intake = hardwareMap.dcMotor.get("intakeMotor");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer = hardwareMap.dcMotor.get("transferMotor");
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        flowerServo = hardwareMap.get(Servo.class, "flowerServo"); // not moved until START
        launcher.init(hardwareMap);
        launcher.stopMotors();

        telemetry.addLine("Calibrating Pinpoint - keep the robot STILL");
        telemetry.update();
        vision = new TurretFixVision(hardwareMap); // AUTO caching, Pinpoint + Kalman filter, Limelight
        follower = vision.createFollower(hardwareMap);
        follower.setPose(start);
        vision.poseWasSet();
        BulkReader bulk = new BulkReader(hardwareMap); // LAST: switches the hubs to MANUAL caching
        aim = new TurretFixAim(start.y());
        aim.syncTo(TurretConstants.ticksToDeg(turret.getCurrentPosition()));

        while (opModeInInit()) {
            bulk.update();
            follower.update();
            Pose p = follower.pose();
            telemetry.addData("Start pose", "%s: (%.1f, %.1f) %.1f°", startSource, start.x(), start.y(),
                    Math.toDegrees(start.heading()));
            if (autoPose == null) {
                telemetry.addLine("No Auto pose: robot on the start spot (28.9, 133.5) facing the audience, turret FRONT.");
            } else {
                telemetry.addLine("Using the Auto's pose and turret zero: do not move the robot before START.");
            }
            telemetry.addData("Pose", "(%.1f, %.1f) %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Turret", "%d ticks (%+.1f°)", turret.getCurrentPosition(),
                    TurretConstants.ticksToDeg(turret.getCurrentPosition()));
            telemetry.update();
        }

        while (opModeIsActive()) {
            bulk.update();

            // ---- drive ----
            double s = gamepad1.right_bumper ? SLOW_SCALE : 1.0;
            double fwd = -gamepad1.left_stick_y, strafe = -gamepad1.left_stick_x;
            double g = driveGain(Math.hypot(fwd, strafe));
            follower.manual(fwd * g * s, strafe * g * s, turnCurve(-gamepad1.right_stick_x) * s);
            follower.update();

            // ---- pose ----
            if (gamepad2.xWasPressed()) vision.on = !vision.on;
            if (gamepad2.bWasPressed()) {
                follower.setPose(TurretFixOdoAim.START);
                vision.poseWasSet();
            }
            vision.update(follower);
            Pose pose = follower.pose();
            Velocity vel = follower.velocity();
            aim.update(pose, vel); // always: keeps the cell choice and wrapping current

            // ---- turret ----
            updateTurret();

            // ---- mechanisms ----
            updateMechanisms(pose);

            addTelemetry(pose);
            telemetry.update();
        }

        turret.setPower(0);
        launcher.stopMotors();
        intake.setPower(0);
        transfer.setPower(0);
        vision.stop();
    }

    // ======================= TURRET =======================
    private void updateTurret() {
        if (gamepad2.aWasPressed()) {
            autoAim = !autoAim;
            turretHome = false;
            holdTicks = Double.NaN;
        }
        if (gamepad2.yWasPressed()) {          // go to 0 (front) and hold; A resumes auto aim
            autoAim = false;
            turretHome = true;
        }
        if (gamepad2.backWasPressed()) {       // "it's pointing at the front NOW": this becomes 0
            turret.setPower(0);
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            pid.reset();
            aim.syncTo(0);
            autoAim = false;
            turretHome = true;
            turretMode = "RE-ZEROED - holding 0 (A = auto aim)";
            return; // this loop's encoder reading is from before the reset
        }

        int now = turret.getCurrentPosition();
        double vel = turret.getVelocity();
        double gp2Stick = -gamepad2.left_stick_x; // stick left = counter-clockwise (+)
        double dpad = (gamepad1.dpad_left ? 1 : 0) - (gamepad1.dpad_right ? 1 : 0);
        double power;

        if (Math.abs(gp2Stick) > OVERRIDE_DEADBAND) {          // 1. manual override beats everything
            power = pid.respectBoundaries(MANUAL_POWER * gp2Stick, now);
            turretHome = false;
            holdTicks = Double.NaN;
            aim.syncTo(TurretConstants.ticksToDeg(now));
            pid.reset();
            turretMode = "MANUAL OVERRIDE (gamepad2 stick)";
        } else if (turretHome) {                               // 2. home: hold 0
            power = pid.update(0, now, vel, 0);
            turretMode = "HOME - holding 0 (A = auto aim)";
        } else if (autoAim) {                                  // 3. odometry auto aim
            power = pid.update(aim.targetTicks(), now, vel, aim.rateTps());
            turretMode = "AUTO AIM - " + (aim.redWallSide() ? "RED WALL" : "AUDIENCE") + " cell";
        } else if (dpad != 0) {                                // 4. auto aim off: gamepad1 dpad turns it
            power = pid.respectBoundaries(MANUAL_POWER * dpad, now);
            holdTicks = Double.NaN;
            aim.syncTo(TurretConstants.ticksToDeg(now));
            pid.reset();
            turretMode = "AIM OFF - dpad turning";
        } else {                                               // 5. auto aim off: hold where it is
            if (Double.isNaN(holdTicks)) holdTicks = TurretFixPidf.clipTarget(now);
            power = pid.update(holdTicks, now, vel, 0);
            turretMode = "AIM OFF - holding (gamepad1 dpad L/R turns, gamepad2 A = auto aim)";
        }
        if (autoAim || turretHome) holdTicks = Double.NaN;
        if (!autoAim) aim.syncTo(TurretConstants.ticksToDeg(now)); // resume auto aim from where it is
        turret.setPower(power);
    }

    // ======================= INTAKE / TRANSFER / LAUNCHER (BioBuzzTeleOp behavior) =======================
    private void updateMechanisms(Pose pose) {
        flowerServo.setPosition(gamepad1.left_bumper ? RAMP_DOWN : RAMP_UP);

        boolean rightDown = gamepad1.right_trigger > TRIGGER_DOWN;
        if (rightDown && !rightTriggerWasDown) intakeOn = !intakeOn;
        rightTriggerWasDown = rightDown;
        if (gamepad1.yWasPressed()) intakeDirection = -intakeDirection;
        intake.setPower(intakeOn ? intakeDirection * INTAKE_POWER : 0);

        boolean shooting = gamepad1.left_trigger > TRIGGER_DOWN;
        if (gamepad1.dpadUpWasPressed()) fullTransfer = !fullTransfer;
        if (gamepad1.dpadDownWasPressed()) kpIndex = (kpIndex + 1) % KP_OPTIONS.length;
        Flywheel.KP = KP_OPTIONS[kpIndex];
        double wheel = launcher.getTicksPerSec();
        if (shooting && !wasShooting) lowestWhileShootingTps = Double.NaN; // new burst
        wasShooting = shooting;
        if (shooting) {
            lowestWhileShootingTps = Double.isNaN(lowestWhileShootingTps) ? wheel : Math.min(lowestWhileShootingTps, wheel);
            transfer.setPower(fullTransfer ? TRANSFER_FEED_FULL : TRANSFER_FEED_SLOW);
        } else {
            transfer.setPower(TRANSFER_DOWN_POWER);
        }

        // Launcher: speed from the turret-to-cell distance (pose always known now), presets, trim
        if (gamepad1.bWasPressed()) fixedTps = fixedTps == FIXED_B_TPS ? Double.NaN : FIXED_B_TPS;
        if (gamepad1.aWasPressed()) fixedTps = fixedTps == FIXED_A_TPS ? Double.NaN : FIXED_A_TPS;
        if (gamepad1.xWasPressed()) fixedTps = fixedTps == FIXED_X_TPS ? Double.NaN : FIXED_X_TPS;
        if (gamepad2.dpadUpWasPressed()) speedTrim += TRIM_STEP;
        if (gamepad2.dpadDownWasPressed()) speedTrim = Math.max(0.5, speedTrim - TRIM_STEP);
        double dist = aim.distanceIn(pose);
        launchTargetTps = speedTrim * (Double.isNaN(fixedTps) ? FlywheelSpeedTable.velocityFor(dist) : fixedTps);
        launcher.setMotorRPM(Flywheel.ticksPerSecToRpm(launchTargetTps)); // must run every loop
    }

    // ======================= TELEMETRY =======================
    private void addTelemetry(Pose pose) {
        int now = turret.getCurrentPosition();
        telemetry.addData("TURRET", "%s", turretMode);
        telemetry.addData("Turret", "%+d ticks (%+.1f°)  target %+.2f ticks  off %+.1f  %s", now,
                TurretConstants.ticksToDeg(now), aim.targetTicks(), aim.targetTicks() - now, pid.terms());
        telemetry.addData("POSE (gp2 B = reset to start)", "x %.1f  y %.1f  heading %.1f°   start: %s",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()), startSource);
        Pose raw = vision.rawPinpoint();
        telemetry.addData("Kalman vs raw Pinpoint", "%+.1f, %+.1f in", pose.x() - raw.x(), pose.y() - raw.y());
        telemetry.addData("Limelight (gp2 X)", vision.status());
        telemetry.addData("Aim", "%s cell (%.1f, %.1f), %.1f in away",
                aim.redWallSide() ? "RED WALL" : "AUDIENCE", aim.targetX(), aim.targetY(), aim.distanceIn(pose));

        double v = launcher.getTicksPerSec();
        boolean atSpeed = Math.abs(v - launchTargetTps) <= LauncherConstants.VELOCITY_TOLERANCE * launchTargetTps;
        telemetry.addData("Launcher", "%s  target %.0f  actual %.0f ticks/s  (%s)",
                launcher.isBoosting() ? "BOOST" : atSpeed ? "READY" : "spinning up",
                launchTargetTps, v, Double.isNaN(fixedTps) ? "AUTO from distance" : "FIXED - press again for auto");
        telemetry.addData("Speed trim (gp2 dpad U/D)", "x%.2f    kP (gp1 dpad down) %.4f", speedTrim, Flywheel.KP);
        telemetry.addData("Intake (RT / Y)", intakeOn ? (intakeDirection > 0 ? "IN" : "OUT") : "off");
        telemetry.addData("Transfer (LT = shoot)", "%s, %s speed", gamepad1.left_trigger > TRIGGER_DOWN ? "FEEDING UP" : "down",
                fullTransfer ? "FULL" : "slow");
        telemetry.addData("Lowest wheel speed while shooting", Double.isNaN(lowestWhileShootingTps) ? "-"
                : String.format(java.util.Locale.US, "%.0f ticks/s (%.0f%% of target)", lowestWhileShootingTps,
                100 * lowestWhileShootingTps / launchTargetTps));
    }

    // ======================= STICK CURVES (same as BioBuzzTeleOp) =======================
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
