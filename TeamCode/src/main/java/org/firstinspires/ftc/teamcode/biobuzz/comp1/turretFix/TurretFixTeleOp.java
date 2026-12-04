package org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.FlywheelSpeedTable;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.LauncherConstants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.advanced.Flywheel;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.AxonEncoder;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.AxonTurretController;
import org.firstinspires.ftc.teamcode.biobuzz.util.BulkReader;

/**
 * BIOBUZZ TELEOP - TURRET FIX (RED): the full BioBuzzTeleOp controls (drive, intake, transfer, flower ramp, launcher,
 * gamepad2 turret failsafe) with the turretFix turret and pose:
 *   - pose = Pinpoint through Pedro's Kalman filter, Limelight X/Y blended in (TurretFixVision; heading = gyro only)
 *   - turret = AXON MAX in CR mode ("TurretServo") + its analog encoder ("TurretEncoder"), AxonTurretController:
 *     odometry aim at the red HIVE cell for the robot's half (TurretFixAim), limits -180 .. +180 deg (0 = front)
 *
 * START POSE: the pose the Auto ended at (TurretFixPoseStore - the Auto must save it). If there is none, the fixed
 * start spot TurretFixOdoAim.START (28.9, 133.5) facing the audience: put the robot there before INIT.
 * TURRET ZERO: none needed. The Axon encoder is ABSOLUTE (AxonEncoder.FRONT_VOLTS = front), so the turret can be
 * anywhere at INIT and never drifts. If front is off, gamepad2 BACK sets it (see below).
 *
 * gamepad1 (driver)
 *   left stick / right stick X - drive (robot-centric) / turn        RIGHT BUMPER (hold) - slow mode
 *   LEFT TRIGGER (hold)  - SHOOT: transfer feeds up into the launcher
 *   RIGHT TRIGGER        - intake on / off            Y - flip intake direction
 *   LEFT BUMPER (hold)   - flower ramp DOWN (otherwise up)
 *   DPAD UP              - transfer feed speed slow <-> full
 *   DPAD DOWN            - launcher kP 0.00122 (start, tuned) -> 0.0015 -> 0.00162 -> 0.0018 -> 0.001
 *   B / A / X            - launcher FIXED speed 1555 / 1605 / 1505 ticks/s (same button again = auto from distance)
 *   DPAD LEFT / RIGHT    - turn the turret by hand while auto aim is OFF (left = counter-clockwise)
 *
 * gamepad2 (operator)
 *   A          - auto aim on / off (off = turret holds where it is; gamepad1 dpad left/right moves it)
 *   X          - Limelight corrections on / off (the Pinpoint keeps tracking)
 *   B          - reset the pose to the fixed start spot (put the robot there first)
 *   Y          - turret to 0 (front) and hold; A = back to auto aim
 *   BACK       - "the turret points at the FRONT right now": this voltage becomes front (0) until the app restarts.
 *                Telemetry shows the voltage: put it in AxonEncoder.FRONT_VOLTS to keep it.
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
    // Gains, tolerance, limits and hand power: AxonTurretController (KP, KD, KV, TOLERANCE_DEG, MIN/MAX_DEG, MANUAL_POWER)
    private static final double OVERRIDE_DEADBAND = 0.15;

    // ======================= INTAKE / TRANSFER / LAUNCHER (same as BioBuzzTeleOp) =======================
    private static final double INTAKE_POWER = 1.0;
    private static final double TRANSFER_FEED_SLOW = -0.6, TRANSFER_FEED_FULL = -0.8;
    private static final double TRANSFER_DOWN_POWER = 0.5;
    private static final double RAMP_UP = 1.0, RAMP_DOWN = 0.380;
    private static final double TRIGGER_DOWN = 0.5;
    private static final double FIXED_B_TPS = 1555, FIXED_A_TPS = 1605, FIXED_X_TPS = 1505;
    private static final double TRIM_STEP = 0.02;
    private static final double[] KP_OPTIONS = {0.001, 0.00122, 0.0015, 0.00162, 0.0018};

    private DcMotor intake, transfer;
    private Servo flowerServo;
    private final Flywheel launcher = new Flywheel();
    private boolean fullTransfer = true, intakeOn = false, rightTriggerWasDown = false, wasShooting = false;
    private double intakeDirection = 1, speedTrim = 1.0, fixedTps = Double.NaN;
    private double lowestWhileShootingTps = Double.NaN, launchTargetTps = FlywheelSpeedTable.DEFAULT_TPS;
    private int kpIndex = 1; // starts at 0.00122 (tuned)

    // ======================= STATE =======================
    private AxonTurretController turret;
    private TurretFixVision vision;
    private TurretFixAim aim;
    private Follower follower;
    private boolean autoAim = true, turretHome = false;
    /** Angle to hold while auto aim is off and nobody is turning it (NaN = take the current position). */
    private double holdDeg = Double.NaN, targetDeg = Double.NaN;
    private String frontStatus = "AxonEncoder.FRONT_VOLTS";
    private String turretMode = "AUTO AIM";
    private String startSource;

    @Override
    public void runOpMode() {
        // Start pose: from the Auto if it saved one, else the fixed start spot
        Pose autoPose = TurretFixPoseStore.take();
        Pose start = autoPose != null ? autoPose : TurretFixOdoAim.START;
        startSource = autoPose != null ? "AUTO end pose" : "fixed start spot";

        turret = new AxonTurretController(hardwareMap); // "TurretServo" (CR) + "TurretEncoder" (analog); power 0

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

        while (opModeInInit()) {
            bulk.update();
            follower.update();
            Pose p = follower.pose();
            turret.update(p.heading()); // reads the Axon encoder
            telemetry.addData("Start pose", "%s: (%.1f, %.1f) %.1f°", startSource, start.x(), start.y(),
                    Math.toDegrees(start.heading()));
            if (autoPose == null) {
                telemetry.addLine("No Auto pose: robot on the start spot (28.9, 133.5) facing the audience.");
            } else {
                telemetry.addLine("Using the Auto's pose: do not move the robot before START.");
            }
            telemetry.addData("Pose", "(%.1f, %.1f) %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Turret (Axon, absolute)", "%+.1f°  (%.3f V, front = %.3f V)  - check: front reads ~0",
                    turret.angleDeg(), turret.volts(), AxonEncoder.FRONT_VOLTS);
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
                turret.resetHeadingTracking(); // the jump is not the robot turning
            }
            vision.update(follower);
            Pose pose = follower.pose();
            Velocity vel = follower.velocity();
            aim.update(pose, vel); // always: keeps the cell choice current
            turret.update(pose.heading()); // reads the Axon encoder + robot turn rate (feedforward)

            // ---- turret ----
            updateTurret();

            // ---- mechanisms ----
            updateMechanisms(pose);

            addTelemetry(pose);
            telemetry.update();
        }

        turret.stop();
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
            holdDeg = Double.NaN;
        }
        if (gamepad2.yWasPressed()) {          // go to 0 (front) and hold; A resumes auto aim
            autoAim = false;
            turretHome = true;
        }
        if (gamepad2.backWasPressed()) {       // "it's pointing at the front NOW": this voltage = front
            AxonEncoder.FRONT_VOLTS = turret.volts();
            turret.stop();
            autoAim = false;
            turretHome = true;
            frontStatus = String.format(java.util.Locale.US,
                    "SET BY gp2 BACK - put %.3f in AxonEncoder.FRONT_VOLTS to keep it", AxonEncoder.FRONT_VOLTS);
            turretMode = "FRONT SET - holding 0 (A = auto aim)";
            return; // this loop's angle was read with the old front
        }

        double now = turret.angleDeg();
        double gp2Stick = -gamepad2.left_stick_x; // stick left = counter-clockwise (+)
        double dpad = (gamepad1.dpad_left ? 1 : 0) - (gamepad1.dpad_right ? 1 : 0);
        targetDeg = Double.NaN;

        if (Math.abs(gp2Stick) > OVERRIDE_DEADBAND) {          // 1. manual override beats everything
            turret.manual(gp2Stick);                           //    (limits still apply)
            turretHome = false;
            holdDeg = Double.NaN;
            turretMode = "MANUAL OVERRIDE (gamepad2 stick)";
        } else if (turretHome) {                               // 2. home: hold front
            targetDeg = 0;
            turret.holdAt(0);
            turretMode = "HOME - holding 0 (A = auto aim)";
        } else if (autoAim) {                                  // 3. odometry auto aim (cancels robot turning)
            targetDeg = AxonTurretController.chooseTarget(aim.desiredDegRaw(), now);
            turret.driveTo(targetDeg);
            turretMode = "AUTO AIM - " + (aim.redWallSide() ? "RED WALL" : "AUDIENCE") + " cell";
        } else if (dpad != 0) {                                // 4. auto aim off: gamepad1 dpad turns it
            turret.manual(dpad);
            holdDeg = Double.NaN;
            turretMode = "AIM OFF - dpad turning";
        } else {                                               // 5. auto aim off: hold where it is
            if (Double.isNaN(holdDeg)) {
                holdDeg = Math.max(AxonTurretController.MIN_DEG, Math.min(AxonTurretController.MAX_DEG, now));
            }
            targetDeg = holdDeg;
            turret.holdAt(holdDeg);
            turretMode = "AIM OFF - holding (gamepad1 dpad L/R turns, gamepad2 A = auto aim)";
        }
        if (autoAim || turretHome) holdDeg = Double.NaN;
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
        double now = turret.angleDeg();
        telemetry.addData("TURRET", "%s", turretMode);
        telemetry.addData("Turret", "%+.1f°  target %s  off %s  power %+.2f  robot turn %.0f°/s", now,
                Double.isNaN(targetDeg) ? "-" : String.format(java.util.Locale.US, "%+.1f°", targetDeg),
                Double.isNaN(targetDeg) ? "-" : String.format(java.util.Locale.US, "%+.1f°", targetDeg - now),
                turret.power(), turret.robotOmegaDeg());
        telemetry.addData("Axon encoder", "%.3f V   front %.3f V (%s)", turret.volts(), AxonEncoder.FRONT_VOLTS,
                frontStatus);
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
