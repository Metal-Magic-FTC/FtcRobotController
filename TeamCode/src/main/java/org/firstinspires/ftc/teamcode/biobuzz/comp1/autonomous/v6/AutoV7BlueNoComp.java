package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * "!!! DCI2 AUTO CLOSE V7 BLUE" (AutoV7Blue) with NO battery-voltage compensation on the launcher: the
 * kS / kV / kP power goes to the motor as is instead of x 12 V / battery. Everything else is AutoV7Blue's code.
 */
@Autonomous(name = "!!! DCI2 AUTO CLOSE V7 BLUE (NO BATT COMP)", group = "BioBuzz")
public class AutoV7BlueNoComp extends AutoV7Blue {
    @Override
    protected boolean launcherVoltageCompensation() {
        return false;
    }
}
