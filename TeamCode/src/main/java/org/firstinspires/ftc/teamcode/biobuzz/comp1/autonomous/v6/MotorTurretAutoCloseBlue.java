package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.MotorTurret;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretDrive;

/**
 * DCI2AutoCloseBlue with the MOTOR turret ("turretMotor", Nandu's PIDF, TurretConstants' measured ticks) instead of the Axon
 * servo (broken). Everything else is DCI2AutoCloseBlue's code. Turret must face the robot FRONT at INIT (encoder resets there).
 */
@Autonomous(name = "!!! MOTOR TURRET AUTO CLOSE V6 BLUE", group = "BioBuzz Motor Turret")
public class MotorTurretAutoCloseBlue extends DCI2AutoCloseBlue {
    @Override
    protected TurretDrive createTurret() {
        return new MotorTurret(hardwareMap);
    }
}
