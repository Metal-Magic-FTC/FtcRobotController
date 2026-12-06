package org.firstinspires.ftc.teamcode.biobuzz.comp1.turret;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.biobuzz.util.BulkReader;

/**
 * AXON TURRET ENCODER CAL: drive the turret by hand and read the encoder, using the SAME AryanAxonTurret math the
 * TeleOp and autos use. Use it to check / fix the turret angle calibration when tracking is off.
 *
 * BEFORE INIT: turret pointing straight out the robot FRONT (it is zeroed at INIT, same as the TeleOp).
 *
 * gamepad1 (or gamepad2)
 *   left stick X        - turn the turret (left = counter-clockwise). Hold RIGHT TRIGGER for slow / fine.
 *   A                   - re-zero: "the turret points at the FRONT right now"
 *   dpad LEFT           - mark "turret is EXACTLY 90 deg LEFT"  (physically, use a square)
 *   dpad RIGHT          - mark "turret is EXACTLY 90 deg RIGHT"
 *   dpad DOWN           - mark "turret is EXACTLY 180 deg (pointing out the back)"
 *   BACK                - clear the marks
 *
 * Each mark compares what the code reads to the true angle and prints the TURRET_REVS_PER_SERVO_REV
 * (AxonEncoder) that would make it read exactly right. If the suggestions from 90 left / 90 right / 180 agree, paste it.
 * If they disagree a lot, the front zero was off: re-zero (A) more carefully and mark again.
 */
@TeleOp(name = "Aryan Axon Turret Encoder Cal", group = "BioBuzz Tests")
public class AryanAxonTurretEncoderCal extends LinearOpMode {

    private static final double FINE_SCALE = 0.35;

    @Override
    public void runOpMode() {
        BulkReader bulk = new BulkReader(hardwareMap);
        AryanAxonTurret turret = new AryanAxonTurret(hardwareMap);

        while (opModeInInit()) {
            bulk.update();
            turret.update();
            telemetry.addLine("Turret must point at the FRONT now (zeroed at INIT).");
            telemetry.addData("Zero", turret.zeroStatus());
            telemetry.addData("Encoder", "%.3f V", turret.volts());
            telemetry.update();
        }

        double left90 = Double.NaN, right90 = Double.NaN, back180 = Double.NaN;
        boolean lastA = false, lastL = false, lastR = false, lastD = false;
        double minV = Double.MAX_VALUE, maxV = -Double.MAX_VALUE;

        while (opModeIsActive()) {
            bulk.update();
            turret.update();
            double v = turret.volts();
            minV = Math.min(minV, v);
            maxV = Math.max(maxV, v);

            boolean a = gamepad1.a || gamepad2.a;
            boolean l = gamepad1.dpad_left || gamepad2.dpad_left;
            boolean r = gamepad1.dpad_right || gamepad2.dpad_right;
            boolean d = gamepad1.dpad_down || gamepad2.dpad_down;
            if (a && !lastA) turret.requestZero();
            if (l && !lastL) left90 = turret.angleDeg();
            if (r && !lastR) right90 = turret.angleDeg();
            if (d && !lastD) back180 = turret.angleDeg();
            if (gamepad1.back || gamepad2.back) left90 = right90 = back180 = Double.NaN;
            lastA = a; lastL = l; lastR = r; lastD = d;

            if (!turret.serviceZero()) {
                double stick = -(Math.abs(gamepad1.left_stick_x) > Math.abs(gamepad2.left_stick_x)
                        ? gamepad1.left_stick_x : gamepad2.left_stick_x); // stick LEFT = turret LEFT (+)
                boolean fine = gamepad1.right_trigger > 0.5 || gamepad2.right_trigger > 0.5;
                turret.manual(Math.abs(stick) < 0.05 ? 0 : stick * (fine ? FINE_SCALE : 1.0));
            }

            telemetry.addData("ANGLE (code reads)", "%+.1f deg   (+ = left)", turret.angleDeg());
            telemetry.addData("ENCODER", "%.3f V   (seen %.3f .. %.3f V)", v, minV, maxV);
            telemetry.addData("Zero", turret.zeroStatus());
            telemetry.addData("Stops (code)", "%+.0f right .. %+.0f left", turret.minDeg(), turret.maxDeg());
            telemetry.addData("Power", "%+.2f", turret.power());
            telemetry.addLine();
            telemetry.addData("Current TURRET_REVS_PER_SERVO_REV", "%.4f", AxonEncoder.TURRET_REVS_PER_SERVO_REV);
            addMark("90 LEFT", left90, 90);
            addMark("90 RIGHT", right90, -90);
            addMark("180 BACK", back180, 180);
            telemetry.addLine();
            telemetry.addLine("stick X turn (R trigger = fine) | A re-zero at front");
            telemetry.addLine("dpad L/R = mark exact 90 left/right | dpad down = mark 180 | BACK clear");
            telemetry.update();
        }
        turret.stop();
    }

    private void addMark(String name, double read, double truth) {
        if (Double.isNaN(read)) {
            telemetry.addData(name, "not marked");
            return;
        }
        // 180 back can read as +180 or -180 depending on which way it turned there: compare magnitudes
        double readMag = truth == 180 ? Math.abs(read) : read;
        if (Math.abs(readMag) < 1) {
            telemetry.addData(name, "read %+.1f  (too small to compute)", read);
            return;
        }
        double suggested = AxonEncoder.TURRET_REVS_PER_SERVO_REV * truth / readMag;
        telemetry.addData(name, "read %+.1f (error %+.1f) -> TURRET_REVS_PER_SERVO_REV = %.4f",
                read, readMag - truth, suggested);
    }
}
