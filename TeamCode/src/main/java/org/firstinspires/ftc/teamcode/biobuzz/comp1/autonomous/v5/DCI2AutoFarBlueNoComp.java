package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v5;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * "!!! DCI2 AUTO FAR BLUE" (DCI2AutoFarBlue) with NO battery-voltage compensation on the launcher: the
 * kS / kV / kP power goes to the motor as is instead of x 12 V / battery. Everything else is DCI2AutoFarBlue's code.
 */
@Autonomous(name = "!!! DCI2 AUTO FAR BLUE (NO BATT COMP)", group = "BioBuzz")
public class DCI2AutoFarBlueNoComp extends DCI2AutoFarBlue {
    @Override
    protected boolean launcherVoltageCompensation() {
        return false;
    }
}
