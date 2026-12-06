package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * BLUE version of "!!! DCI2 AUTO CLOSE RED" (AutoV6): runs EXACTLY the same code. The field is rotated 180 deg for
 * blue (not mirrored), so the same start spot, paths, turret aim and launcher speeds are right as they are, measured
 * from the robot's own start. The only difference: each AprilTag is read as its rotated twin (blue 38-45 <-> red
 * 30-37), so the HIVE tip wait sees the blue HIVE. Change AutoV6 and this changes with it.
 *
 * Place the robot on the blue side exactly as on red, rotated 180 deg around the field center.
 */
@Autonomous(name = "!!! DCI2 AUTO CLOSE BLUE", group = "BioBuzz")
public class DCI2AutoCloseBlue extends AutoV6 {
    @Override
    protected boolean blueAlliance() {
        return true;
    }
}
