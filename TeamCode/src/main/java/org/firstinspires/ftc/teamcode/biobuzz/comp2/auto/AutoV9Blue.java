package org.firstinspires.ftc.teamcode.biobuzz.comp2.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * AUTO V9 (BLUE): AutoV9 on the blue side, same code. The field is rotated 180 deg for blue (not mirrored), so place the
 * robot exactly as on red, rotated 180 deg around the field center.
 */
@Autonomous(name = "!!! COMP 2 AUTO CLOSE V9 BLUE", group = "BioBuzz Comp 2")
public class AutoV9Blue extends AutoV9 {
    @Override
    protected boolean blueAlliance() {
        return true;
    }
}
