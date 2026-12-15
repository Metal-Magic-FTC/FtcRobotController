package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.handoff;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.pedro.Constants;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.teleOp.OdoOnlyTeleOpRed;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.AryanAxonTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.RedHiveGoal;

/**
 * HANDOFF TEST AUTO (red): drives the sample path (52.5, 7.5, 90) -> (10.6, 95.9, 180) while the turret aims at the
 * ODO ONLY goal points, then holds. Every loop it saves the robot pose + turret "front" voltage + turret angle in
 * AutoHandoff, so "!!! DCI2 TELEOP RED (ODO ONLY, FROM AUTO)" starts exactly where this left off.
 * Set-up: robot at START facing UP (+Y), turret pointing straight out the FRONT at INIT (that's where it zeroes).
 */
@Autonomous(name = "Aryan Handoff Test Auto (Red)", group = "BioBuzz")
public class HandoffTestAuto extends LinearOpMode {

    /** true = turret aims at the goal while driving (tests carrying a turned turret into TeleOp). false = holds 0. */
    public static boolean AIM_DURING_AUTO = true;
    public static double PATH_TIMEOUT_SEC = 8.0;

    private Follower follower;
    private AryanAxonTurret turret;
    private final RedHiveGoal goal = new RedHiveGoal(PathsHandoffTest.START.y());

    @Override
    public void runOpMode() {
        AutoHandoff.clear();
        turret = new AryanAxonTurret(hardwareMap); // zeroes during INIT: must face FRONT
        follower = Constants.create(hardwareMap);
        follower.setPose(PathsHandoffTest.START);
        PathsHandoffTest paths = new PathsHandoffTest();

        while (opModeInInit()) {
            follower.update();
            turret.update();
            telemetry.addLine("HANDOFF TEST AUTO: robot at (52.5, 7.5) facing UP, turret pointing FRONT.");
            telemetry.addData("Turret", turret.zeroStatus());
            show("INIT");
        }
        if (isStopRequested()) return;

        follower.follow(paths.path1());
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && follower.isBusy() && timer.seconds() < PATH_TIMEOUT_SEC) {
            step();
            show("driving the path");
        }
        follower.hold(follower.pose());
        while (opModeIsActive()) { // done: keep holding + saving until the auto ends
            step();
            show("DONE - holding. Now run \"!!! DCI2 TELEOP RED (ODO ONLY, FROM AUTO)\"");
        }
        turret.stop();
        save(); // final values
    }

    private void step() {
        follower.update();
        turret.update();
        Pose pose = follower.pose();
        turret.updateHeading(pose.heading());
        if (AIM_DURING_AUTO && turret.isZeroed()) {
            goal.update(pose.y());
            boolean top = goal.aimingTop();
            turret.aimAt(pose.x(), pose.y(), pose.heading(), OdoOnlyTeleOpRed.GOAL_X,
                    top ? OdoOnlyTeleOpRed.GOAL_TOP_Y : OdoOnlyTeleOpRed.GOAL_BOTTOM_Y);
        } else if (turret.isZeroed()) {
            turret.holdDeg(0);
        }
        save();
    }

    private void save() {
        AutoHandoff.save(follower.pose(), turret.frontVolts(), turret.angleDeg());
    }

    private void show(String state) {
        Pose p = follower.pose();
        telemetry.addData("State", state);
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Turret", "%+.1f°  (front %.3f V)", turret.angleDeg(), turret.frontVolts());
        telemetry.update();
    }
}
