package org.firstinspires.ftc.teamcode.biobuzz.comp1.teleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * "!!! DCI2 TELEOP BLUE" (DCI2TeleOpBlue) with NO battery-voltage compensation on the launcher: the
 * kS / kV / kP power goes to the motor as is instead of x 12 V / battery. Everything else is DCI2TeleOpBlue's code.
 */
@TeleOp(name = "!!! DCI2 TELEOP BLUE (NO BATT COMP)", group = "BioBuzz")
public class DCI2TeleOpBlueNoComp extends DCI2TeleOpBlue {
    @Override
    protected boolean launcherVoltageCompensation() {
        return false;
    }
}
