package org.firstinspires.ftc.teamcode.biobuzz.comp1.teleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.MotorTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretDrive;

/**
 * AryansTeleOpRed with the MOTOR turret ("turretMotor", Nandu's PIDF, TurretConstants' measured ticks) instead of the Axon
 * servo (broken). Everything else is AryansTeleOpRed's code. Turret must face the robot FRONT at INIT (encoder resets there).
 */
@TeleOp(name = "!!! MOTOR TURRET TELEOP RED", group = "BioBuzz Motor Turret")
public class MotorTurretTeleOpRed extends AryansTeleOpRed {
    @Override
    protected TurretDrive createTurret() {
        return new MotorTurret(hardwareMap);
    }
}
