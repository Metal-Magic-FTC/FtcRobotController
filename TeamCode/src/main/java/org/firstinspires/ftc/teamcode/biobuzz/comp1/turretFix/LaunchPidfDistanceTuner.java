package org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.FlywheelSpeedTable;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.launcher.advanced.Flywheel;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.AryanAxonTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.biobuzz.util.BulkReader;

import java.io.File;
import java.io.FileWriter;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * LAUNCH SPEED vs DISTANCE TUNER (RED): Aryan's TeleOp driving / intake / transfer / flower ramp, the turret LOCKED at
 * 0 (straight out the FRONT - aim by turning the robot), and full PIDF + transfer tuning on gamepad2. Record a data
 * point (distance, launcher speed) for every spot where shots score, then fit the regression in Desmos.
 *
 * DISTANCE = turret pivot to the chosen red HIVE cell (red wall cell if the robot is on the far half, audience cell
 * if on the audience half), inches:
 *   LIMELIGHT (when the red HIVE tags are seen, HIVE at rest): measured straight from the tags, averaged over the last
 *     DIST_WINDOW_SEC. Does not depend on odometry drift.
 *   ODOMETRY otherwise: Pinpoint + Kalman pose (TurretFixVision), which the Limelight also corrects.
 * START: on the start spot (28.9, 133.5) facing the audience (or after an Auto that saved its pose), turret FRONT.
 *
 * LAUNCHER CONTROLLER (12 V power, voltage compensated, flywheel RPM units - same units as Flywheel, so KS / KV / KP
 * paste straight back into launcher/advanced/Flywheel):
 *   power = KS + KV * targetRPM + KP * error + KI * integral(error) + KD * d(error)/dt
 *   BOOST (on/off): full power while the wheel is more than 5% under the target (after a ball), back at 1.5%.
 *
 * gamepad1 (driver, as Aryan's TeleOp)
 *   left stick / right stick X - drive / turn        RIGHT BUMPER (hold) - slow
 *   LEFT TRIGGER (hold) - SHOOT: transfer feeds up        RIGHT TRIGGER - intake on / off     Y - flip intake
 *   LEFT BUMPER (hold)  - flower ramp DOWN
 *   B / A / X           - jump the launcher target to 1555 / 1605 / 1505 ticks/s
 *
 * gamepad2 (tuning)
 *   Y / A               - launcher target +50 / -50 ticks/s
 *   DPAD LEFT / RIGHT   - select: KP, KI, KD, KV (F), KS, BOOST, TRANSFER FEED
 *   DPAD UP / DOWN      - selected value + / - one step (BOOST: on / off)
 *   RIGHT / LEFT BUMPER - step x10 / /10 (gains); transfer feed steps 0.05
 *   X                   - RECORD a data point (do it right after a shot that scores)
 *   B                   - delete the last data point
 *   BACK                - reset the integral (I) term
 *   RIGHT STICK CLICK   - re-zero the turret: "it points at the FRONT right now"
 *
 * DATA: every point is shown as  (distance, ticks/s)  - type them into a Desmos table, then fit y1 ~ a x1 + b (or
 * a x1^2 + b x1 + c). They are also appended to /sdcard/FIRST/data/launch_tuning.csv on the Control Hub.
 */
@TeleOp(name = "Launch PIDF + Distance Tuner (Red)", group = "BioBuzz Tests")
public class LaunchPidfDistanceTuner extends LinearOpMode {

    // ======================= STEPS / LIMITS =======================
    private static final double VELOCITY_STEP_TPS = 10;
    private static final double MIN_TPS = 0, MAX_TPS = 2600;
    private static final double TRANSFER_STEP = 0.05;
    private static final double I_MAX_POWER = 0.2;          // integral can add at most this much power
    private static final double D_FILTER = 0.3;             // low-pass on the error derivative (0..1, lower = smoother)
    private static final double BOOST_BELOW = 0.05, BOOST_EXIT = 0.015;
    private static final double DIST_WINDOW_SEC = 0.5;      // Limelight distance averaged over this
    private static final double DIST_FRESH_SEC = 0.3;       // older than this: fall back to odometry
    private static final double MAX_TAG_RANGE_IN = 110;
    private static final double MAX_HEIGHT_ERR_IN = 2.0;    // HIVE not at rest: no Limelight distance

    // ======================= AS ARYAN'S TELEOP =======================
    private static final double SLOW_SCALE = 0.4;
    private static final double TURN_POWER = 3.0, TURN_MAX = 0.9, TURN_DEADBAND = 0.05;
    private static final double DRIVE_EXPO = 0.4, DRIVE_DEADBAND = 0.05;
    private static final double INTAKE_POWER = 1.0, TRANSFER_DOWN_POWER = 0.5, TRIGGER_DOWN = 0.5;
    private static final double RAMP_UP = 0.730, RAMP_DOWN = 0.140;
    private static final double FIXED_B_TPS = 1555, FIXED_A_TPS = 1605, FIXED_X_TPS = 1505;

    // ======================= TUNABLE (start from the current Flywheel values) =======================
    private static final String[] ITEMS = {"KP", "KI", "KD", "KV (F)", "KS", "BOOST", "TRANSFER FEED"};
    private double kP = Flywheel.KP, kI = 0, kD = 0, kV = Flywheel.KV, kS = Flywheel.KS;
    private boolean boostOn = Flywheel.BOOST_ENABLED;
    /** Transfer power feeding UP while shooting (magnitude; the motor runs it negative). Aryan's default 0.8. */
    private double transferFeed = 0.8;
    private final double[] steps = {0.0001, 0.0001, 0.00001, 0.000005, 0.01};
    private int selected = 0;

    // ======================= STATE =======================
    private DcMotor intake, transfer;
    private Servo flowerServo;
    private AryanAxonTurret turret;
    private final Flywheel launcher = new Flywheel();
    private TurretFixVision vision;
    private TurretFixAim aim;
    private Follower follower;
    private boolean intakeOn = false, rightTriggerWasDown = false, wasShooting = false, boosting = false;
    private double intakeDirection = 1, targetTps = FlywheelSpeedTable.DEFAULT_TPS;
    private double integral = 0, lastError = Double.NaN, dErr = 0, avgTps = 0;
    private double lowestWhileShooting = Double.NaN, lastBurstLowest = Double.NaN;
    private final ElapsedTime clock = new ElapsedTime();
    private double lastTime = Double.NaN;
    private double pTerm, iTerm, dTerm, fTerm, power;

    // Limelight distance: {time, distance}
    private final ArrayDeque<double[]> llDist = new ArrayDeque<>();
    private double lastFrameTs = Double.NaN;
    private String llStatus = "-";
    private double distance = Double.NaN;
    private String distSource = "-";

    /** {distance, targetTps, avgTps, lowestLastBurst, transferFeed, battery} */
    private final List<double[]> points = new ArrayList<>();
    private final List<String> pointSources = new ArrayList<>();
    private String fileStatus = "";

    @Override
    public void runOpMode() {
        turret = new AryanAxonTurret(hardwareMap); // ZEROES the turret here: it must face the FRONT at INIT
        intake = hardwareMap.dcMotor.get("intakeMotor");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer = hardwareMap.dcMotor.get("transferMotor");
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        flowerServo = hardwareMap.get(Servo.class, "flowerServo"); // not moved until START
        launcher.init(hardwareMap);
        launcher.stopMotors();

        Pose autoPose = TurretFixPoseStore.take();
        Pose start = autoPose != null ? autoPose : TurretFixOdoAim.START;
        telemetry.addLine("Calibrating Pinpoint - keep the robot STILL");
        telemetry.update();
        vision = new TurretFixVision(hardwareMap);
        follower = vision.createFollower(hardwareMap);
        follower.setPose(start);
        vision.poseWasSet();
        BulkReader bulk = new BulkReader(hardwareMap); // LAST: switches the hubs to MANUAL caching
        aim = new TurretFixAim(start.y());

        while (opModeInInit()) {
            bulk.update();
            turret.update();
            follower.update();
            telemetry.addLine("Turret ZEROED at INIT: it must face the robot FRONT.");
            telemetry.addData("Start pose", "%s (%.1f, %.1f) %.0f°", autoPose != null ? "AUTO end pose" : "start spot",
                    start.x(), start.y(), Math.toDegrees(start.heading()));
            telemetry.addData("Turret zero", turret.zeroStatus());
            telemetry.update();
        }
        clock.reset();

        while (opModeIsActive()) {
            bulk.update();
            turret.update();

            // ---- drive ----
            double s = gamepad1.right_bumper ? SLOW_SCALE : 1.0;
            double fwd = -gamepad1.left_stick_y, strafe = -gamepad1.left_stick_x;
            double g = driveGain(Math.hypot(fwd, strafe));
            follower.manual(fwd * g * s, strafe * g * s, turnCurve(-gamepad1.right_stick_x) * s);
            follower.update();
            vision.update(follower);
            Pose pose = follower.pose();
            turret.updateHeading(pose.heading());
            aim.update(pose, follower.velocity()); // only for the cell choice and the "turn the robot" hint

            // ---- turret: locked at 0 ----
            if (gamepad2.rightStickButtonWasPressed()) turret.requestZero();
            if (!turret.serviceZero()) turret.holdDeg(0);

            // ---- distance ----
            updateLimelightDistance(pose);
            double now = clock.seconds();
            while (!llDist.isEmpty() && now - llDist.peekFirst()[0] > DIST_WINDOW_SEC) llDist.removeFirst();
            if (!llDist.isEmpty() && now - llDist.peekLast()[0] <= DIST_FRESH_SEC) {
                double sum = 0;
                for (double[] d : llDist) sum += d[1];
                distance = sum / llDist.size();
                distSource = "LIMELIGHT (" + llDist.size() + " frames)";
            } else {
                distance = aim.distanceIn(pose);
                distSource = "ODOMETRY";
            }

            // ---- tuning (gamepad2) + presets (gamepad1) ----
            handleTuningButtons();

            // ---- intake / transfer / ramp ----
            flowerServo.setPosition(gamepad1.left_bumper ? RAMP_DOWN : RAMP_UP);
            boolean rightDown = gamepad1.right_trigger > TRIGGER_DOWN;
            if (rightDown && !rightTriggerWasDown) intakeOn = !intakeOn;
            rightTriggerWasDown = rightDown;
            if (gamepad1.yWasPressed()) intakeDirection = -intakeDirection;
            intake.setPower(intakeOn ? intakeDirection * INTAKE_POWER : 0);
            boolean shooting = gamepad1.left_trigger > TRIGGER_DOWN;
            double wheel = launcher.getTicksPerSec();
            if (shooting && !wasShooting) lowestWhileShooting = Double.NaN;  // new burst
            if (!shooting && wasShooting) lastBurstLowest = lowestWhileShooting;
            wasShooting = shooting;
            if (shooting) {
                lowestWhileShooting = Double.isNaN(lowestWhileShooting) ? wheel : Math.min(lowestWhileShooting, wheel);
                transfer.setPower(-transferFeed);
            } else {
                transfer.setPower(intakeOn ? TRANSFER_DOWN_POWER : 0);
            }

            // ---- launcher PIDF ----
            runLauncher(wheel);

            addTelemetry(pose);
            telemetry.update();
        }
        launcher.stopMotors();
        turret.stop();
        intake.setPower(0);
        transfer.setPower(0);
        vision.stop();
    }

    // ======================= LAUNCHER =======================
    private void runLauncher(double tps) {
        double now = clock.seconds();
        double dt = Double.isNaN(lastTime) ? 0 : Math.min(now - lastTime, 0.1);
        lastTime = now;
        avgTps += 0.1 * (tps - avgTps);
        if (targetTps <= 0) {
            launcher.stopMotors();
            integral = 0;
            lastError = Double.NaN;
            power = pTerm = iTerm = dTerm = fTerm = 0;
            boosting = false;
            return;
        }
        double targetRpm = Flywheel.ticksPerSecToRpm(targetTps), rpm = Flywheel.ticksPerSecToRpm(tps);
        double error = targetRpm - rpm;

        if (boostOn) {
            if (!boosting && rpm < targetRpm * (1 - BOOST_BELOW)) boosting = true;
            if (boosting && rpm >= targetRpm * (1 - BOOST_EXIT)) boosting = false;
        } else {
            boosting = false;
        }

        if (dt > 0 && !Double.isNaN(lastError)) dErr += D_FILTER * ((error - lastError) / dt - dErr);
        lastError = error;
        if (!boosting && dt > 0) integral += error * dt; // no wind-up while boosting
        if (kI > 0) integral = Math.max(-I_MAX_POWER / kI, Math.min(I_MAX_POWER / kI, integral));

        fTerm = kS + kV * targetRpm;
        pTerm = kP * error;
        iTerm = kI * integral;
        dTerm = kD * dErr;
        if (boosting) {
            power = 1.0;
            launcher.setMotorPower(1.0);
        } else {
            power = fTerm + pTerm + iTerm + dTerm;
            launcher.setCompensatedPower(power);
        }
    }

    // ======================= BUTTONS =======================
    private void handleTuningButtons() {
        if (gamepad2.yWasPressed()) targetTps = Math.min(MAX_TPS, targetTps + VELOCITY_STEP_TPS);
        if (gamepad2.aWasPressed()) targetTps = Math.max(MIN_TPS, targetTps - VELOCITY_STEP_TPS);
//        if (gamepad1.bWasPressed()) targetTps = FIXED_B_TPS;
//        if (gamepad1.aWasPressed()) targetTps = FIXED_A_TPS;
//        if (gamepad1.xWasPressed()) targetTps = FIXED_X_TPS;

        if (gamepad2.dpadRightWasPressed()) selected = (selected + 1) % ITEMS.length;
        if (gamepad2.dpadLeftWasPressed()) selected = (selected + ITEMS.length - 1) % ITEMS.length;
        if (selected < steps.length) {
            if (gamepad2.rightBumperWasPressed()) steps[selected] *= 10;
            if (gamepad2.leftBumperWasPressed()) steps[selected] /= 10;
        }
        int dir = (gamepad2.dpadUpWasPressed() ? 1 : 0) - (gamepad2.dpadDownWasPressed() ? 1 : 0);
        if (dir != 0) {
            switch (selected) {
                case 0: kP = Math.max(0, kP + dir * steps[0]); break;
                case 1: kI = Math.max(0, kI + dir * steps[1]); break;
                case 2: kD = Math.max(0, kD + dir * steps[2]); break;
                case 3: kV = Math.max(0, kV + dir * steps[3]); break;
                case 4: kS = Math.max(0, kS + dir * steps[4]); break;
                case 5: boostOn = dir > 0; break;
                default: transferFeed = Math.max(0, Math.min(1, transferFeed + dir * TRANSFER_STEP));
            }
        }
        if (gamepad2.backWasPressed()) integral = 0;

        if (gamepad2.xWasPressed()) recordPoint();
        if (gamepad2.bWasPressed() && !points.isEmpty()) {
            points.remove(points.size() - 1);
            pointSources.remove(pointSources.size() - 1);
        }
    }

    private void recordPoint() {
        if (Double.isNaN(distance)) return;
        double battery = launcher.batteryVoltage();
        points.add(new double[]{distance, targetTps, avgTps, lastBurstLowest, transferFeed, battery});
        pointSources.add(distSource.startsWith("LIME") ? "LL" : "odo");
        try {
            File file = new File(AppUtil.ROBOT_DATA_DIR, "launch_tuning.csv");
            boolean header = !file.exists();
            try (FileWriter w = new FileWriter(file, true)) {
                if (header) {
                    w.write("distance_in,target_tps,avg_tps,lowest_last_burst_tps,transfer_feed,battery_v,source,"
                            + "kP,kI,kD,kV,kS,boost\n");
                }
                w.write(String.format(Locale.US, "%.2f,%.0f,%.0f,%.0f,%.2f,%.2f,%s,%.6f,%.6f,%.6f,%.8f,%.4f,%b\n",
                        distance, targetTps, avgTps, lastBurstLowest, transferFeed, battery,
                        pointSources.get(pointSources.size() - 1), kP, kI, kD, kV, kS, boostOn));
            }
            fileStatus = "saved to " + file.getPath();
        } catch (Exception e) {
            fileStatus = "file save FAILED: " + e.getMessage();
        }
    }

    // ======================= LIMELIGHT DISTANCE =======================
    /**
     * Distance from the turret pivot to the chosen cell, straight from the tags: every red HIVE tag seen gives the
     * cell's position in the ROBOT frame as (tag seen from the robot) + (cell - tag on the field, turned into the robot
     * frame). Tags on the target cell are used when seen (their offset to the cell is only a few inches, so the
     * heading hardly matters); otherwise any red HIVE tag.
     */
    private void updateLimelightDistance(Pose pose) {
        LLResult r = vision.limelight().getLatestResult();
        if (r == null || !r.isValid() || r.getStaleness() > 100) {
            llStatus = "no fresh frame";
            return;
        }
        if (r.getTimestamp() == lastFrameTs) return; // same camera frame
        lastFrameTs = r.getTimestamp();

        List<Integer> ids = new ArrayList<>();
        List<double[]> rob = new ArrayList<>();
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            int id = f.getFiducialId();
            if (TurretFixField.cellSign(id) == 0 || f.getTargetPoseCameraSpace() == null) continue;
            Position p = f.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
            double range = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (p.z <= 0 || range > MAX_TAG_RANGE_IN) continue;
            ids.add(id);
            rob.add(TurretFixField.cameraToRobot(p.x, p.y, p.z));
        }
        if (ids.isEmpty()) {
            llStatus = "no red HIVE tags";
            return;
        }
        int n = ids.size();
        int[] idArr = new int[n];
        double[] heights = new double[n];
        for (int i = 0; i < n; i++) {
            idArr[i] = ids.get(i);
            heights[i] = rob.get(i)[2];
        }
        double[][] table = TurretFixField.pickTable(idArr, heights);
        double hErr = table == null ? Double.POSITIVE_INFINITY : TurretFixField.heightError(table, idArr, heights);
        if (hErr > MAX_HEIGHT_ERR_IN) {
            llStatus = String.format(Locale.US, "HIVE moving (heights off %.1f in)", hErr);
            return;
        }
        int targetCell = aim.redWallSide() ? 1 : -1;
        boolean anyOnTarget = false;
        for (int id : idArr) anyOnTarget |= TurretFixField.cellSign(id) == targetCell;

        double h = pose.heading(), c = Math.cos(h), s = Math.sin(h);
        double sumF = 0, sumL = 0;
        int used = 0;
        for (int i = 0; i < n; i++) {
            if (anyOnTarget && TurretFixField.cellSign(idArr[i]) != targetCell) continue;
            double[] t = TurretFixField.tag(table, idArr[i]);
            if (t == null) continue;
            double dx = aim.targetX() - t[0], dy = aim.targetY() - t[1];     // cell - tag, field frame
            sumF += rob.get(i)[0] + (c * dx + s * dy);                        // ... turned into the robot frame
            sumL += rob.get(i)[1] + (-s * dx + c * dy);
            used++;
        }
        if (used == 0) return;
        double cellF = sumF / used - TurretConstants.TURRET_FORWARD_IN, cellL = sumL / used - TurretConstants.TURRET_LEFT_IN;
        llDist.addLast(new double[]{clock.seconds(), Math.hypot(cellF, cellL)});
        llStatus = String.format(Locale.US, "%d tags (%s cell)", used, anyOnTarget ? "target" : "other");
    }

    // ======================= TELEMETRY =======================
    private void addTelemetry(Pose pose) {
        double tps = launcher.getTicksPerSec();
        telemetry.addData("DISTANCE", "%.1f in  from %s", distance, distSource);
        telemetry.addData("LAUNCHER", "target %.0f  actual %.0f  avg %.0f ticks/s  (%.0f RPM)  %s",
                targetTps, tps, avgTps, Flywheel.ticksPerSecToRpm(targetTps), boosting ? "BOOST" : "");
        telemetry.addData("Table says for this distance", "%.0f ticks/s", FlywheelSpeedTable.velocityFor(distance));
        telemetry.addData("Lowest in last burst", Double.isNaN(lastBurstLowest) ? "-"
                : String.format(Locale.US, "%.0f ticks/s (%.0f%% of target)", lastBurstLowest, 100 * lastBurstLowest / targetTps));
        telemetry.addData("Aim", "turret locked at 0 - turn the robot %s %.1f°  (%s cell)",
                aim.desiredDegRaw() >= 0 ? "LEFT" : "RIGHT", Math.abs(aim.desiredDegRaw()),
                aim.redWallSide() ? "RED WALL" : "AUDIENCE");
        telemetry.addLine();
        for (int i = 0; i < ITEMS.length; i++) {
            String value;
            switch (i) {
                case 0: value = fmt(kP); break;
                case 1: value = fmt(kI); break;
                case 2: value = fmt(kD); break;
                case 3: value = fmt(kV); break;
                case 4: value = fmt(kS); break;
                case 5: value = boostOn ? "ON" : "off"; break;
                default: value = String.format(Locale.US, "%.2f", transferFeed);
            }
            String step = i < steps.length ? "   step " + fmt(steps[i]) : i == 6 ? "   step 0.05" : "";
            telemetry.addLine((i == selected ? ">> " : "    ") + ITEMS[i] + " = " + value + step);
        }
        telemetry.addData("Terms", "F %.3f  P %+.3f  I %+.3f  D %+.3f  -> %.3f  (battery %.1f V)",
                fTerm, pTerm, iTerm, dTerm, power, launcher.batteryVoltage());
        telemetry.addLine(String.format(Locale.US, "Paste into Flywheel: KS = %.4f; KV = %.8f; KP = %.6f;  (KI %.6f  KD %.6f)",
                kS, kV, kP, kI, kD));
        telemetry.addLine();
        telemetry.addData("DATA POINTS (gp2 X record, B delete)", "%d   %s", points.size(), fileStatus);
        for (int i = 0; i < points.size(); i++) {
            double[] p = points.get(i);
            telemetry.addLine(String.format(Locale.US, "%2d: (%.1f, %.0f)   avg %.0f  low %.0f  feed %.2f  %.1fV  %s",
                    i + 1, p[0], p[1], p[2], p[3], p[4], p[5], pointSources.get(i)));
        }
        telemetry.addLine();
        telemetry.addData("Limelight distance", llStatus);
        telemetry.addData("Pose", "(%.1f, %.1f) %.1f°   %s", pose.x(), pose.y(), Math.toDegrees(pose.heading()), vision.status());
        telemetry.addData("Turret", "%+.1f° (locked at 0)  zero: %s", turret.angleDeg(), turret.zeroStatus());
        telemetry.addData("Intake / transfer", "%s / %s", intakeOn ? (intakeDirection > 0 ? "IN" : "OUT") : "off",
                gamepad1.left_trigger > TRIGGER_DOWN ? "FEEDING" : intakeOn ? "backward" : "off");
    }

    private static String fmt(double v) {
        return String.format(Locale.US, "%.6g", v);
    }

    // ======================= STICK CURVES (as Aryan's TeleOp) =======================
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
