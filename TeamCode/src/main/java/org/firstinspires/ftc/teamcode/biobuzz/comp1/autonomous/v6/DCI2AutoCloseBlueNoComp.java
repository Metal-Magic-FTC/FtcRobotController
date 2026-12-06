package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * "!!! DCI2 AUTO CLOSE BLUE" (DCI2AutoCloseBlue) with NO battery-voltage compensation on the launcher: the
 * kS / kV / kP power goes to the motor as is instead of x 12 V / battery. Everything else is DCI2AutoCloseBlue's code.
 */
@Autonomous(name = "!!! DCI2 AUTO CLOSE BLUE (NO BATT COMP)", group = "BioBuzz")
public class DCI2AutoCloseBlueNoComp extends DCI2AutoCloseBlue {
    @Override
    protected boolean launcherVoltageCompensation() {
        return false;
    }
}
