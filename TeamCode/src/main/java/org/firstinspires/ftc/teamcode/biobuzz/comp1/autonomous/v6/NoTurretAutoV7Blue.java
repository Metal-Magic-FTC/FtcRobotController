package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.FixedTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretDrive;

/**
 * AutoV7Blue with NO TURRET: the launcher is fixed pointing out the robot FRONT, so the ROBOT turns to aim.
 * Before every shot the robot turns in place to face the goal (up to 1.5 s), then shoots.
 * No turret hardware is used. Everything else is AutoV7Blue's code (same start position, paths, launcher).
 */
@Autonomous(name = "!!! NO TURRET AUTO CLOSE V7 BLUE", group = "BioBuzz No Turret")
public class NoTurretAutoV7Blue extends AutoV7Blue {
    @Override
    protected TurretDrive createTurret() {
        return new FixedTurret();
    }
}
