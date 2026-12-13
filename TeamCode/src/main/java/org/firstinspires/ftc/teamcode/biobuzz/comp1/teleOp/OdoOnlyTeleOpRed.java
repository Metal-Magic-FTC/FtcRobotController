package org.firstinspires.ftc.teamcode.biobuzz.comp1.teleOp;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * "!!! DCI2 TELEOP RED" (the comp TeleOp) but ODOMETRY ONLY: the Limelight is never used (no tag locks, corrections,
 * force updates or re-localizing). The robot is localized from INIT at START_POSE: put it there before INIT.
 * gamepad1 CIRCLE = "the robot is at START_POSE right now": resets the odometry there. gamepad2 Y corner reset still
 * works. Everything else (driving, turret, launcher, controls) is the comp TeleOp's code.
 */
@TeleOp(name = "!!! DCI2 TELEOP RED (ODO ONLY)", group = "BioBuzz")
public class OdoOnlyTeleOpRed extends AryansTeleOpRed {

    /** Start: top-left corner, facing DOWN (-90 deg), from MagicMotion. */
    public static final Pose START_POSE = PoseFactory.degrees().of(5.41, 133.79, -90);

    @Override
    protected boolean odometryOnly() {
        return true;
    }

    @Override
    protected Pose odometryStartPose() {
        return START_POSE;
    }
}
