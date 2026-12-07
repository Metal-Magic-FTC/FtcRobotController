package org.firstinspires.ftc.teamcode.biobuzz.comp1.teleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.MotorTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretDrive;

/**
 * DCI2TeleOpBlue with the MOTOR turret ("turretMotor", Nandu's PIDF, TurretConstants' measured ticks) instead of the Axon
 * servo (broken). Everything else is DCI2TeleOpBlue's code. Turret must face the robot FRONT at INIT (encoder resets there).
 */
@TeleOp(name = "!!! MOTOR TURRET TELEOP BLUE", group = "BioBuzz Motor Turret")
public class MotorTurretTeleOpBlue extends DCI2TeleOpBlue {
    @Override
    protected TurretDrive createTurret() {
        return new MotorTurret(hardwareMap);
    }
}
