package org.firstinspires.ftc.teamcode.biobuzz.comp1.teleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.FixedTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretDrive;

/**
 * DCI2TeleOpBlue with NO TURRET: the launcher is fixed pointing out the robot FRONT, so the ROBOT turns to aim.
 * Hold gamepad1 SQUARE and the robot turns itself to face the goal (you can still drive); or turn by hand.
 * No turret hardware is used. Everything else is DCI2TeleOpBlue's code (same start position, paths, launcher).
 */
@TeleOp(name = "!!! NO TURRET TELEOP BLUE", group = "BioBuzz No Turret")
public class NoTurretTeleOpBlue extends DCI2TeleOpBlue {
    @Override
    protected TurretDrive createTurret() {
        return new FixedTurret();
    }
}
