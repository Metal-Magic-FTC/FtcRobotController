package org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.advanced.Flywheel;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.biobuzz.util.BulkReader;

/**
 * TURRET FIX - RED, ODOMETRY AIM TEST: drive around, the turret always points at the inside of a red HIVE cell,
 * picked by which half of the field the robot is in (TurretFixAim):
 *   robot Y > 72 (far / red wall half)  -> RED WALL cell (tags 30-33), (59.25, 87.44)
 *   robot Y < 72 (audience half)        -> AUDIENCE cell (tags 34-37), (59.25, 56.56)
 * It only switches after crossing the Y = 72 line by 3 in, so it doesn't flip back and forth on it.
 *
 * POSE: Pinpoint through Pedro's Kalman filter with Limelight X/Y blended in (TurretFixVision). Heading = gyro only.
 *
 * TURRET (no TurretController): each loop the angle that points at the HIVE, wrapped (+/- 360) into the limits closest
 * to where it is already going, as an exact tick target, then either
 *   USE_PIDF = true  -> TurretFixPidf (tuned in "Turret Fix - PIDF Tuner"), with feedforward from the robot's motion
 *   USE_PIDF = false -> FIXED power TURRET_POWER (no PID): stop within STOP_TICKS, go again past RESTART_TICKS
 * BOUNDARIES (TurretConstants, same as BioBuzzTeleOp), always: target inside MIN_DEG..MAX_DEG; power toward a hard
 * stop shrinks inside EDGE_SLOW_TICKS and is zero at / past it.
 *
 * LAUNCHER: held at LAUNCHER_RPM (flywheel RPM) after START.
 *
 * BEFORE PRESSING INIT
 *   1. Robot at START: center (28.9, 133.5), FACING THE AUDIENCE (heading 270).
 *   2. Turret pointing straight out the robot FRONT: INIT makes that turret position 0 ticks.
 *   3. Robot still while the Pinpoint calibrates.
 *
 * gamepad1
 *   left stick / right stick X - drive (robot-centric) / turn      right bumper - slow
 *   A - auto aim on / off (off = go to 0 ticks and stay there)
 *   X - Limelight corrections on / off
 *   B - reset the pose to START (put the robot back on the start spot first)
 */
@TeleOp(name = "Turret Fix - Odo Aim (Red)", group = "Turret Fix")
public class TurretFixOdoAim extends LinearOpMode {

    /** Start spot: center of the robot, facing the audience. */
    public static final Pose START = new Pose(28.9, 133.5, Math.toRadians(270));

    // ======================= TURRET =======================
    /** false = FIXED power below (no PID). true = TurretFixPidf. The same boundaries apply either way. */
    public static final boolean USE_PIDF = true;
    /** The one and only turret power in FIXED mode: no PID. */
    public static final double TURRET_POWER = 0.3;
    /** FIXED mode: stop (power 0, BRAKE) within this many ticks of the target (400 ticks = one turret turn). */
    public static final int STOP_TICKS = 3;
    /** FIXED mode: once stopped, only start moving again when the target is more than this far away. */
    public static final int RESTART_TICKS = 6;
    /** PIDF mode: stops correcting inside this many ticks (1 tick = 0.9 deg). Raise to 2 if it buzzes at rest. */
    public static final double AIM_TOLERANCE_TICKS = 1.0;

    // ======================= LAUNCHER =======================
    /** Flywheel (wheel) RPM, held after START. Same controller as BioBuzzTeleOp (launcher/advanced/Flywheel). */
    public static final double LAUNCHER_RPM = 1700;

    // Drive feel - same as BioBuzzTeleOp
    private static final double SLOW_SCALE = 0.4;
    private static final double TURN_POWER = 3.0, TURN_MAX = 0.9, TURN_DEADBAND = 0.05;
    private static final double DRIVE_EXPO = 0.4, DRIVE_DEADBAND = 0.05;

    private DcMotorEx turret;
    private final TurretFixPidf pid = new TurretFixPidf();
    private final Flywheel launcher = new Flywheel();
    private boolean moving = false; // FIXED mode: false = stopped at the target
    private double lastPower = 0;

    /** Fixed power toward the target: +/-TURRET_POWER or 0. No PID - the size of the error does not change it. */
    private double fixedPower(double errorTicks) {
        double away = Math.abs(errorTicks);
        if (moving && away <= STOP_TICKS) moving = false;      // arrived: stop
        else if (!moving && away > RESTART_TICKS) moving = true; // target moved away: go again
        return moving ? Math.signum(errorTicks) * TURRET_POWER : 0;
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
        pid.tolerance = AIM_TOLERANCE_TICKS;

        telemetry.addLine("Calibrating Pinpoint - keep the robot STILL");
        telemetry.update();
        TurretFixVision vision = new TurretFixVision(hardwareMap); // AUTO caching, Pinpoint + Kalman, Limelight
        Follower follower = vision.createFollower(hardwareMap);
        follower.setPose(START);
        vision.poseWasSet();
        launcher.init(hardwareMap); // "launchMotor"; sets AUTO caching, so it goes BEFORE the BulkReader
        launcher.stopMotors();      // spins up only after START
        BulkReader bulk = new BulkReader(hardwareMap); // LAST: switches the hubs to MANUAL caching
        TurretFixAim aim = new TurretFixAim(START.y());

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
            if (gamepad1.xWasPressed()) vision.on = !vision.on;
            if (gamepad1.bWasPressed()) {
                follower.setPose(START);
                vision.poseWasSet();
            }
            vision.update(follower);
            Pose pose = follower.pose();
            Velocity vel = follower.velocity();

            aim.update(pose, vel);
            if (!autoAim) aim.syncTo(0);
            double target = autoAim ? aim.targetTicks() : 0;
            double rate = autoAim ? aim.rateTps() : 0;
            int now = turret.getCurrentPosition();
            double power = USE_PIDF
                    ? pid.update(target, now, turret.getVelocity(), rate)  // boundaries applied inside
                    : pid.respectBoundaries(fixedPower(target - now), now);
            turret.setPower(power);
            lastPower = power;
            launcher.setMotorRPM(LAUNCHER_RPM); // custom controller: must be called every loop

            telemetry.addData("Auto aim (A)", autoAim ? "ON - pointing at the red HIVE" : "OFF - going to 0");
            telemetry.addData("Target cell", "%s (tags %s) - robot is on the %s side of Y = 72",
                    aim.redWallSide() ? "RED WALL" : "AUDIENCE", aim.redWallSide() ? "30-33" : "34-37",
                    aim.redWallSide() ? "red wall / far" : "audience");
            telemetry.addData("Turret control", USE_PIDF ? "PIDF  " + pid.terms()
                    : String.format(java.util.Locale.US, "FIXED %.2f power (no PID)", TURRET_POWER));
            telemetry.addData("Pose (B = reset)", "(%.1f, %.1f) %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Launcher", "%.0f / %.0f RPM  %s", launcher.getRPM(), LAUNCHER_RPM,
                    launcher.isBoosting() ? "BOOST" : "");
            telemetry.addData("Limelight (X)", vision.status());
            Pose raw = vision.rawPinpoint();
            telemetry.addData("Kalman vs raw Pinpoint", "%+.1f, %+.1f in", pose.x() - raw.x(), pose.y() - raw.y());
            telemetry.addData("Aim point", "(%.1f, %.1f), %.1f in away, %+.1f° from robot front", aim.targetX(),
                    aim.targetY(), aim.distanceIn(pose), aim.desiredDegRaw());
            telemetry.addData("Turret target", "%+.2f°  = %+.2f ticks, moving %+.0f ticks/s", aim.targetDeg(), target, rate);
            telemetry.addData("Turret now", "%+d ticks (%+.1f°)  off by %+.1f ticks  power %.2f", now,
                    TurretConstants.ticksToDeg(now), target - now, lastPower);
            telemetry.addData("Limits", "aim %+.0f .. %+.0f°, hard stops %+d .. %+d ticks",
                    TurretConstants.MIN_DEG, TurretConstants.MAX_DEG,
                    degToTicks(TurretConstants.HARD_MIN_DEG), degToTicks(TurretConstants.HARD_MAX_DEG));
            telemetry.update();
        }
        turret.setPower(0);
        launcher.stopMotors();
        vision.stop();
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
