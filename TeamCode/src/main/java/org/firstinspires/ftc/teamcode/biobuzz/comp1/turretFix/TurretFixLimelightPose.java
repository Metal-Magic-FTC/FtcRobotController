package org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * TURRET FIX - LIMELIGHT POSE TEST: reads the red HIVE AprilTags and works out where the robot is and which way it
 * faces. Nothing moves. New code (TurretFixField); only the camera placement comes from the old vision code.
 *   tags 30-33 = RED WALL cell, tags 34-37 = AUDIENCE cell (other IDs are listed but not used)
 *
 * Each frame:
 *   1. every tag's 3D position from the Limelight (camera space) -> robot frame, using the camera placement
 *   2. which MEASURED tag table fits (HIVE resting red wall cell up / audience cell up), by the tags' heights
 *   3. the robot pose that best lines the tags up with their measured positions (needs 2+ measured tags)
 *
 * MEASURING HELP: with the robot on the turretFix start spot (28.9, 133.5) facing the audience, each tag line also
 * shows "@START" = where the camera puts that tag on the field from there. Compare it with your tape measurement.
 * Once the tags are measured, "vs START" should read near 0 in / 0 deg on the start spot.
 *
 * gamepad1: A - restart the averages
 */
@TeleOp(name = "Turret Fix - Limelight Pose Test", group = "Turret Fix")
public class TurretFixLimelightPose extends LinearOpMode {

    private static final int AVERAGE_FRAMES = 15;
    /** Ignore tags farther than this (3D solve gets noisy far away). */
    private static final double MAX_RANGE_IN = 110.0;

    private final ArrayDeque<double[]> recent = new ArrayDeque<>(); // {x, y, cos h, sin h}

    @Override
    public void runOpMode() {
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(TurretFixField.APRILTAG_PIPELINE);
        limelight.start();

        while (opModeInInit()) {
            telemetry.addLine("Press START, then point the Limelight at the red HIVE.");
            telemetry.update();
        }

        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) recent.clear();
            LLResult result = limelight.getLatestResult();
            if (result == null || !result.isValid()) {
                telemetry.addLine("No valid Limelight result (pipeline " + TurretFixField.APRILTAG_PIPELINE + "?)");
                telemetry.update();
                continue;
            }
            frame(result);
            telemetry.update();
        }
        limelight.stop();
    }

    private void frame(LLResult result) {
        telemetry.addData("Latency", "%.0f ms capture + %.0f ms processing, staleness %d ms",
                result.getCaptureLatency(), result.getTargetingLatency(), result.getStaleness());
        double sx = TurretFixOdoAim.START.x(), sy = TurretFixOdoAim.START.y(), sh = TurretFixOdoAim.START.heading();

        // ---- 1. tags -> robot frame ----
        List<Integer> ids = new ArrayList<>();
        List<double[]> robot = new ArrayList<>(); // {forward, left, height, range}
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            Pose3D cam = tag.getTargetPoseCameraSpace();
            if (cam == null) continue;
            Position p = cam.getPosition().toUnit(DistanceUnit.INCH);
            if (p.z <= 0) continue; // no 3D solve
            double range = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            double[] r = TurretFixField.cameraToRobot(p.x, p.y, p.z);
            double[] atStart = TurretFixField.tagFromKnownPose(sx, sy, sh, r[0], r[1], r[2]);
            boolean red = TurretFixField.cellSign(id) != 0;
            telemetry.addLine(String.format(Locale.US,
                    "tag %d %-8s %5.1f in | fwd %+6.1f left %+6.1f h %5.1f | @START (%.1f, %.1f, %.1f)%s",
                    id, TurretFixField.cellName(id), range, r[0], r[1], r[2], atStart[0], atStart[1], atStart[2],
                    !red ? " (not red HIVE)" : range > MAX_RANGE_IN ? " (too far)" : ""));
            if (!red || range > MAX_RANGE_IN) continue;
            ids.add(id);
            robot.add(new double[]{r[0], r[1], r[2], range});
        }
        if (ids.isEmpty()) {
            telemetry.addLine("No red HIVE tags (30-37) in view.");
            return;
        }

        // ---- 2. which measured table (HIVE resting position) fits the seen heights ----
        int[] idArr = new int[ids.size()];
        double[] heights = new double[ids.size()];
        for (int i = 0; i < idArr.length; i++) {
            idArr[i] = ids.get(i);
            heights[i] = robot.get(i)[2];
        }
        double[][] table = TurretFixField.pickTable(idArr, heights);
        if (table == null) {
            telemetry.addLine("NO TAGS MEASURED YET: fill in TAGS_RED_WALL_UP / TAGS_AUDIENCE_UP in TurretFixField.");
            telemetry.addLine("(Robot on the start spot? The @START numbers above are where the camera puts each tag.)");
            return;
        }
        telemetry.addData("HIVE", "%s  (tag heights off by %.1f in on average)", TurretFixField.tableName(table),
                TurretFixField.heightError(table, idArr, heights));

        // ---- 3. solve with the measured positions ----
        List<double[]> fl = new ArrayList<>(), xy = new ArrayList<>();
        List<Double> w = new ArrayList<>();
        StringBuilder missing = new StringBuilder();
        for (int i = 0; i < idArr.length; i++) {
            double[] t = TurretFixField.tag(table, idArr[i]);
            if (t == null) {
                missing.append(' ').append(idArr[i]);
                continue;
            }
            fl.add(new double[]{robot.get(i)[0], robot.get(i)[1]});
            xy.add(new double[]{t[0], t[1]});
            w.add(1.0 / (robot.get(i)[3] * robot.get(i)[3]));
        }
        if (missing.length() > 0) telemetry.addData("Seen but not measured (ignored)", missing.toString());
        int n = fl.size();
        double[] wArr = new double[n];
        for (int i = 0; i < n; i++) wArr[i] = w.get(i);
        double[] pose = TurretFixField.solvePose(fl.toArray(new double[0][]), xy.toArray(new double[0][]), wArr);
        if (pose == null) {
            telemetry.addLine("POSE: need 2+ measured tags spread apart (ideally 3-4 on one cell).");
            return;
        }
        recent.addLast(new double[]{pose[0], pose[1], Math.cos(pose[2]), Math.sin(pose[2])});
        while (recent.size() > AVERAGE_FRAMES) recent.removeFirst();
        double ax = 0, ay = 0, ac = 0, as = 0;
        for (double[] r : recent) { ax += r[0]; ay += r[1]; ac += r[2]; as += r[3]; }
        ax /= recent.size();
        ay /= recent.size();
        double ah = Math.atan2(as, ac);

        telemetry.addLine();
        telemetry.addData("ROBOT (this frame)", "x %.1f  y %.1f  heading %.1f°  (%d tags, fit %.2f in)",
                pose[0], pose[1], wrapDeg(Math.toDegrees(pose[2])), n, pose[3]);
        telemetry.addData("ROBOT (avg " + recent.size() + ")", "x %.1f  y %.1f  heading %.1f°", ax, ay, wrapDeg(Math.toDegrees(ah)));
        telemetry.addData("vs START", "%.1f in away, heading %+.1f°  (start (%.1f, %.1f) %.0f°)",
                Math.hypot(ax - sx, ay - sy), wrapDeg(Math.toDegrees(ah - sh)), sx, sy, Math.toDegrees(sh));
        telemetry.addData("Side", "%s half -> turret would aim at the %s cell",
                ay > TurretFixField.HALF_LINE_Y ? "far / red wall" : "audience",
                ay > TurretFixField.HALF_LINE_Y ? "RED WALL (30-33)" : "AUDIENCE (34-37)");
    }

    private static double wrapDeg(double d) {
        d %= 360.0;
        if (d > 180) d -= 360;
        if (d <= -180) d += 360;
        return d;
    }
}
