package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v5;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.MotorTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretDrive;

/**
 * DCI2AutoFarBlue with the MOTOR turret ("turretMotor", Nandu's PIDF, TurretConstants' measured ticks) instead of the Axon
 * servo (broken). Everything else is DCI2AutoFarBlue's code. Turret must face the robot FRONT at INIT (encoder resets there).
 */
@Autonomous(name = "!!! MOTOR TURRET AUTO FAR BLUE", group = "BioBuzz Motor Turret")
public class MotorTurretAutoFarBlue extends DCI2AutoFarBlue {
    @Override
    protected TurretDrive createTurret() {
        return new MotorTurret(hardwareMap);
    }
}
