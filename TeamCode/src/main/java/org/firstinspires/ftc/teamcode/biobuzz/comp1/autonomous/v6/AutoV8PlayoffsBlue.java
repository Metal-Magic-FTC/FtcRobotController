package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** AUTO V8 PLAYOFFS (BLUE): AutoV8Playoffs on the blue side (field rotated 180 deg, same code). */
@Autonomous(name = "!!! DCI2 AUTO CLOSE V8 PLAYOFFS BLUE", group = "BioBuzz")
public class AutoV8PlayoffsBlue extends AutoV8Playoffs {
    @Override
    protected boolean blueAlliance() {
        return true;
    }
}
