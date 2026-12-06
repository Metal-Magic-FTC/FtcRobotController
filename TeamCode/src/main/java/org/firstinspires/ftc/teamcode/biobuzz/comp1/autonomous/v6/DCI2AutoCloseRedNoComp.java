package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * "!!! DCI2 AUTO CLOSE RED" (AutoV6) with NO battery-voltage compensation on the launcher: the
 * kS / kV / kP power goes to the motor as is instead of x 12 V / battery. Everything else is AutoV6's code.
 */
@Autonomous(name = "!!! DCI2 AUTO CLOSE RED (NO BATT COMP)", group = "BioBuzz")
public class DCI2AutoCloseRedNoComp extends AutoV6 {
    @Override
    protected boolean launcherVoltageCompensation() {
        return false;
    }
}
