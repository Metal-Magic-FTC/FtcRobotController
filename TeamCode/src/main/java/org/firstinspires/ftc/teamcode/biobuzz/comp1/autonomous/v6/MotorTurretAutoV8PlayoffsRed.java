package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.MotorTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretDrive;

/**
 * AutoV8Playoffs with the MOTOR turret ("turretMotor", Nandu's PIDF, TurretConstants' measured ticks) instead of the Axon
 * servo (broken). Everything else is AutoV8Playoffs's code. Turret must face the robot FRONT at INIT (encoder resets there).
 */
@Autonomous(name = "!!! MOTOR TURRET AUTO V8 PLAYOFFS RED", group = "BioBuzz Motor Turret")
public class MotorTurretAutoV8PlayoffsRed extends AutoV8Playoffs {
    @Override
    protected TurretDrive createTurret() {
        return new MotorTurret(hardwareMap);
    }
}
