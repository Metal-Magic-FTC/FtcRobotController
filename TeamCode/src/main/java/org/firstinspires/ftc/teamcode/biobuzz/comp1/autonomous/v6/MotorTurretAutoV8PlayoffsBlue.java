package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.MotorTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretDrive;

/**
 * AutoV8PlayoffsBlue with the MOTOR turret ("turretMotor", Nandu's PIDF, TurretConstants' measured ticks) instead of the Axon
 * servo (broken). Everything else is AutoV8PlayoffsBlue's code. Turret must face the robot FRONT at INIT (encoder resets there).
 */
@Autonomous(name = "!!! MOTOR TURRET AUTO V8 PLAYOFFS BLUE", group = "BioBuzz Motor Turret")
public class MotorTurretAutoV8PlayoffsBlue extends AutoV8PlayoffsBlue {
    @Override
    protected TurretDrive createTurret() {
        return new MotorTurret(hardwareMap);
    }
}
