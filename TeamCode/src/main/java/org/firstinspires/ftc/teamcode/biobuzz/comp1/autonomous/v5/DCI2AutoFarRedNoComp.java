package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v5;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * "!!! DCI2 AUTO FAR RED" (AutoV5) with NO battery-voltage compensation on the launcher: the
 * kS / kV / kP power goes to the motor as is instead of x 12 V / battery. Everything else is AutoV5's code.
 */
@Autonomous(name = "!!! DCI2 AUTO FAR RED (NO BATT COMP)", group = "BioBuzz")
public class DCI2AutoFarRedNoComp extends AutoV5 {
    @Override
    protected boolean launcherVoltageCompensation() {
        return false;
    }
}
