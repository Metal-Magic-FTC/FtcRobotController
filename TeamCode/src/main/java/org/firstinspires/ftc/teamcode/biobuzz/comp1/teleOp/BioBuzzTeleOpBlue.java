package org.firstinspires.ftc.teamcode.biobuzz.comp1.teleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.BlueHiveGoal;
import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.HiveGoal;

/**
 * BLUE alliance: exactly BioBuzzTeleOp (Red), but the turret aims at - and the launcher speed is picked from the
 * distance to - the BLUE HIVE (BlueHiveGoal, X = 84.75) instead of the red one.
 *
 * Nothing else needs mirroring: driving is robot-centric, and the Limelight localization places the robot from the
 * tags of BOTH HIVEs at their true field positions, so the pose is correct on either side. Every change made to
 * BioBuzzTeleOp applies here automatically. Controls, telemetry and setup are the same (see BioBuzzTeleOp).
 */
@TeleOp(name = "BioBuzz TeleOp (Blue)", group = "BioBuzz")
public class BioBuzzTeleOpBlue extends BioBuzzTeleOp {

    @Override
    protected HiveGoal createGoal() {
        return new BlueHiveGoal(0);
    }
}
