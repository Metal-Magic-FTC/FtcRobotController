package org.firstinspires.ftc.teamcode.biobuzz.comp2.teleop;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * "!!! COMP 2 TELEOP RED" (the comp TeleOp) but ODOMETRY ONLY: the Limelight is never used (no tag locks, corrections,
 * force updates or re-localizing). The robot is localized from INIT at START_POSE: put it there before INIT.
 * gamepad1 CIRCLE = "the robot is at START_POSE right now": resets the odometry there. gamepad2 Y corner reset still
 * works. Everything else (driving, turret, launcher, controls) is the comp TeleOp's code.
 */
@TeleOp(name = "!!! COMP 2 TELEOP RED (ODO ONLY)", group = "BioBuzz Comp 2")
public class OdoOnlyTeleOpRed extends AryansTeleOpRed {

    /** Start: top-left corner, facing DOWN (-90 deg), from MagicMotion. */
    public static final Pose START_POSE = PoseFactory.degrees().of(5.41, 133.79, -90);

    /**
     * Aim point (MagicMotion): TOP half of the field aims at (57.17, 95.27); BOTTOM half at the same point mirrored
     * across the half line Y = 72: (57.17, 48.73).
     */
    public static final double GOAL_X = 57.17, GOAL_TOP_Y = 95.27, GOAL_BOTTOM_Y = 144.0 - GOAL_TOP_Y;

    @Override
    protected double goalX(boolean top) {
        return GOAL_X;
    }

    @Override
    protected double goalY(boolean top) {
        return top ? GOAL_TOP_Y : GOAL_BOTTOM_Y;
    }

    /** Turret runs EXACTLY the tuned AxonTurretController gains (AryanAxonTurretTuner), no TeleOp-only tweaks. */
    @Override
    protected boolean useTeleOpTurretTweaks() {
        return false;
    }

    @Override
    protected boolean odometryOnly() {
        return true;
    }

    @Override
    protected Pose odometryStartPose() {
        return START_POSE;
    }
}
