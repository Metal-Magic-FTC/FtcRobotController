package org.firstinspires.ftc.teamcode.biobuzz.comp1.teleOp;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.handoff.AutoHandoff;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.handoff.PathsHandoffTest;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.AryanAxonTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretDrive;

/**
 * "!!! DCI2 TELEOP RED (ODO ONLY)" but it STARTS WHERE THE AUTO ENDED ("Aryan Handoff Test Auto (Red)"):
 *   - robot pose = the auto's last pose
 *   - turret = the auto's "front" voltage, so it is NOT re-zeroed at INIT and does not need to face the front
 * If there's no fresh auto data (app restarted, > 2 min, or no auto run) it falls back to the auto's END pose
 * (10.6, 95.9, facing 180) and zeroes the turret at INIT as usual (turret must face FRONT then).
 * gamepad1 CIRCLE = "the robot is at the auto's END spot (10.6, 95.9, 180) right now": resets the odometry there.
 * Everything else is the ODO ONLY TeleOp.
 */
@TeleOp(name = "!!! DCI2 TELEOP RED (ODO ONLY, FROM AUTO)", group = "BioBuzz")
public class OdoOnlyFromAutoTeleOpRed extends OdoOnlyTeleOpRed {

    private Pose handoffPose = AutoHandoff.pose();     // grabbed once, when the OpMode is created
    private final double handoffFrontVolts = AutoHandoff.turretFrontVolts();
    private final double handoffTurretDeg = AutoHandoff.turretDeg();
    private final double handoffAgeSec = AutoHandoff.ageSec();

    @Override
    protected TurretDrive createTurret() {
        TurretDrive t = super.createTurret();
        if (t instanceof AryanAxonTurret && !Double.isNaN(handoffFrontVolts)) {
            ((AryanAxonTurret) t).startFromHandoff(handoffFrontVolts);
        }
        return t;
    }

    /** First call (INIT): the auto's last pose if fresh. Later calls (gamepad1 CIRCLE): the auto's END spot. */
    @Override
    protected Pose odometryStartPose() {
        if (handoffPose != null) {
            Pose p = handoffPose;
            handoffPose = null;
            AutoHandoff.clear(); // used: a later run of this TeleOp must not start from it again
            telemetry.log().add(String.format(java.util.Locale.US,
                    "FROM AUTO (%.0f s old): x %.1f y %.1f heading %.1f°, turret %+.1f°", handoffAgeSec, p.x(), p.y(),
                    Math.toDegrees(p.heading()), handoffTurretDeg));
            return p;
        }
        return PathsHandoffTest.END;
    }
}
