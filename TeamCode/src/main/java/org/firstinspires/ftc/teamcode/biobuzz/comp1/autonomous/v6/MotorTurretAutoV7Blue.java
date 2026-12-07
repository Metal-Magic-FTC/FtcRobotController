package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.MotorTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretDrive;

/**
 * AutoV7Blue with the MOTOR turret ("turretMotor", Nandu's PIDF, TurretConstants' measured ticks) instead of the Axon
 * servo (broken). Everything else is AutoV7Blue's code. Turret must face the robot FRONT at INIT (encoder resets there).
 */
@Autonomous(name = "!!! MOTOR TURRET AUTO CLOSE V7 BLUE", group = "BioBuzz Motor Turret")
public class MotorTurretAutoV7Blue extends AutoV7Blue {
    @Override
    protected TurretDrive createTurret() {
        return new MotorTurret(hardwareMap);
    }
}
