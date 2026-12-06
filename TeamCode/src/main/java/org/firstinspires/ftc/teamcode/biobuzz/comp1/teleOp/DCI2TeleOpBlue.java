package org.firstinspires.ftc.teamcode.biobuzz.comp1.teleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * BLUE version of "!!! DCI2 TELEOP RED" (AryansTeleOpRed): runs EXACTLY the same code and controls. The field is
 * rotated 180 deg for blue (not mirrored): each AprilTag is read as its rotated twin (blue 38-45 <-> red 30-37), so
 * the Limelight localizes the robot on the rotated field, and the turret's "red HIVE" aim point is then the BLUE HIVE
 * cell in real life. Telemetry still says "RED" / "BLUE" HIVE for the rotated field (RED = your own HIVE). Change
 * AryansTeleOpRed and this changes with it.
 */
@TeleOp(name = "!!! DCI2 TELEOP BLUE", group = "BioBuzz")
public class DCI2TeleOpBlue extends AryansTeleOpRed {
    @Override
    protected boolean blueAlliance() {
        return true;
    }
}
