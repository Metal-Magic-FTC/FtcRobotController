package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * AUTO V7 (BLUE): runs EXACTLY AutoV7's code. The field is rotated 180 deg for blue (not mirrored), so the same paths,
 * aim and speeds are right as they are; only the AprilTags are read as their rotated twins (blue 38-45 <-> red 30-37).
 * Place the robot on the blue side exactly as on red, rotated 180 deg around the field center.
 */
@Autonomous(name = "!!! DCI2 AUTO CLOSE V7 BLUE", group = "BioBuzz")
public class AutoV7Blue extends AutoV7 {
    @Override
    protected boolean blueAlliance() {
        return true;
    }
}
