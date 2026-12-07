package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.FixedTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretDrive;

/**
 * DCI2AutoCloseBlue with NO TURRET: the launcher is fixed pointing out the robot FRONT, so the ROBOT turns to aim.
 * Before every shot the robot turns in place to face the goal (up to 1.5 s), then shoots.
 * No turret hardware is used. Everything else is DCI2AutoCloseBlue's code (same start position, paths, launcher).
 */
@Autonomous(name = "!!! NO TURRET AUTO CLOSE V6 BLUE", group = "BioBuzz No Turret")
public class NoTurretAutoCloseBlue extends DCI2AutoCloseBlue {
    @Override
    protected TurretDrive createTurret() {
        return new FixedTurret();
    }
}
