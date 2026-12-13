package org.firstinspires.ftc.teamcode.biobuzz.comp2.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** AUTO V8 PLAYOFFS (BLUE): AutoV8Playoffs on the blue side (field rotated 180 deg, same code). */
@Autonomous(name = "!!! COMP 2 AUTO CLOSE V8 PLAYOFFS BLUE", group = "BioBuzz Comp 2")
public class AutoV8PlayoffsBlue extends AutoV8Playoffs {
    @Override
    protected boolean blueAlliance() {
        return true;
    }
}
