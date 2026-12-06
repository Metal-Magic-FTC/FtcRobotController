package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * "!!! DCI2 AUTO CLOSE V7 RED" (AutoV7) with NO battery-voltage compensation on the launcher: the
 * kS / kV / kP power goes to the motor as is instead of x 12 V / battery. Everything else is AutoV7's code.
 */
@Autonomous(name = "!!! DCI2 AUTO CLOSE V7 RED (NO BATT COMP)", group = "BioBuzz")
public class AutoV7NoComp extends AutoV7 {
    @Override
    protected boolean launcherVoltageCompensation() {
        return false;
    }
}
