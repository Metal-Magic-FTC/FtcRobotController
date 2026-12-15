package org.firstinspires.ftc.teamcode.biobuzz.comp1.turret;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.Locale;

/**
 * AXON TURRET ENCODER SETUP - a step-by-step wizard. Finds, from scratch:
 *   - how many encoder volts = how many turret degrees  -> AxonEncoder.TURRET_REVS_PER_SERVO_REV
 *   - where the RIGHT and LEFT hard stops are           -> AryanAxonTurret.MIN_DEG / MAX_DEG
 *   - whether the encoder counts the same way as the code expects
 * It does NOT use the current numbers (they may be wrong), and it ignores the code's stop limits so you can reach the
 * real stops - the turret is driven SLOWLY, so go gently into the stops.
 *
 * Follow the screen. Drive the turret with gamepad1 LEFT STICK X (hold RIGHT TRIGGER = slow / fine).
 *   STEP 1  point the turret STRAIGHT OUT THE FRONT                         -> A
 *   STEP 2  turn it exactly 180 deg to the RIGHT (pointing out the back)    -> A
 *           or exactly 180 deg to the LEFT                                  -> B
 *   STEP 3  turn it all the way RIGHT, gently against the hard stop         -> A
 *   STEP 4  turn it all the way LEFT, gently against the hard stop          -> A
 *   DONE    the numbers to paste are on screen (and in the robot log as "TURRET ENCODER SETUP"). The angle keeps
 *           updating with the NEW numbers: point it 90 left / 90 right / front to check them.
 * BACK = start over.
 */
@TeleOp(name = "Aryan Axon Turret Encoder Setup", group = "BioBuzz Tests")
public class AryanAxonTurretEncoderCal extends LinearOpMode {

    private static final double FULL_TURN_VOLTS = AryanAxonTurret.FULL_TURN_VOLTS;
    private static final double DRIVE_POWER = 0.25, FINE_POWER = 0.10;

    private CRServo servo;
    private AnalogInput encoder;

    // unwrapped encoder: volts moved since the FRONT mark (handles the 3.3 V <-> 0 V wrap)
    private double lastVolts = Double.NaN, volts = 0, sinceFrontVolts = 0;

    private int step = 1;
    /** Turret degrees per encoder volt, signed so LEFT = +. NaN until step 2. */
    private double degPerVolt = Double.NaN;
    private double rightStopDeg = Double.NaN, leftStopDeg = Double.NaN;
    private boolean lastA, lastB, lastBack;

    @Override
    public void runOpMode() {
        servo = hardwareMap.get(CRServo.class, AxonTurretController.SERVO_NAME);
        servo.setDirection(AryanAxonTurret.SERVO_REVERSED != AryanAxonTurret.MIRRORED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD); // same as the real turret
        servo.setPower(0); // PWM on: wakes the Axon so its encoder wire reports
        encoder = hardwareMap.get(AnalogInput.class, AxonEncoder.ENCODER_NAME);

        while (opModeInInit()) {
            readEncoder();
            telemetry.addLine("AXON TURRET ENCODER SETUP");
            telemetry.addLine("Press START, then follow the steps. Drive with gamepad1 LEFT STICK X");
            telemetry.addLine("(hold RIGHT TRIGGER for slow). It moves slowly and ignores the code's limits.");
            telemetry.addData("Encoder", "%.3f V", volts);
            telemetry.update();
        }

        while (opModeIsActive()) {
            readEncoder();
            drive();

            boolean a = gamepad1.a, b = gamepad1.b, back = gamepad1.back;
            boolean aPressed = a && !lastA, bPressed = b && !lastB;
            if (back && !lastBack) restart();
            lastA = a;
            lastB = b;
            lastBack = back;

            switch (step) {
                case 1:
                    if (aPressed) {
                        sinceFrontVolts = 0; // FRONT = here
                        step = 2;
                    }
                    break;
                case 2:
                    if ((aPressed || bPressed) && Math.abs(sinceFrontVolts) > 0.2) {
                        double turned = aPressed ? -180.0 : 180.0; // right = -, left = +
                        degPerVolt = turned / sinceFrontVolts;
                        step = 3;
                    }
                    break;
                case 3:
                    if (aPressed) {
                        rightStopDeg = angleDeg();
                        step = 4;
                    }
                    break;
                case 4:
                    if (aPressed) {
                        leftStopDeg = angleDeg();
                        step = 5;
                        RobotLog.ii("TURRET ENCODER SETUP", pasteRatio() + " | " + pasteStops());
                    }
                    break;
                default:
                    break;
            }
            showScreen();
        }
        servo.setPower(0);
    }

    // ======================= SCREEN =======================
    private void showScreen() {
        switch (step) {
            case 1:
                telemetry.addLine("STEP 1 of 4: point the turret STRAIGHT OUT THE ROBOT FRONT.");
                telemetry.addLine("Line it up carefully (square / tile edge), then press A.");
                break;
            case 2:
                telemetry.addLine("STEP 2 of 4: turn the turret EXACTLY 180° (pointing straight out the BACK).");
                telemetry.addLine("Went RIGHT (clockwise)? press A.   Went LEFT (counter-clockwise)? press B.");
                telemetry.addLine("Line it up carefully - this sets degrees per volt for everything.");
                telemetry.addData("Moved so far", "%+.3f V from front", sinceFrontVolts);
                break;
            case 3:
                telemetry.addLine("STEP 3 of 4: turn it all the way RIGHT (clockwise), GENTLY against the hard stop.");
                telemetry.addLine("Press A while it is touching the stop.");
                telemetry.addData("Angle", "%+.1f°", angleDeg());
                break;
            case 4:
                telemetry.addLine("STEP 4 of 4: turn it all the way LEFT (counter-clockwise), GENTLY against the stop.");
                telemetry.addLine("Press A while it is touching the stop.");
                telemetry.addData("Angle", "%+.1f°", angleDeg());
                telemetry.addData("Right stop", "%+.1f°", rightStopDeg);
                break;
            default:
                telemetry.addLine("DONE. Paste these in:");
                telemetry.addLine("AxonEncoder.java:      " + pasteRatio());
                telemetry.addLine("AryanAxonTurret.java:  " + pasteStops());
                if (stopsSwapped()) {
                    telemetry.addLine("!! The RIGHT stop read higher than the LEFT stop: step 2's button didn't match the");
                    telemetry.addLine("!! way you turned (A = right, B = left), or steps 3 / 4 went the other way.");
                    telemetry.addLine("!! The ratio is still right. Stops above are sorted, but redo (BACK) to be sure,");
                    telemetry.addLine("!! and ignore the encoder direction line below.");
                }
                telemetry.addData("Encoder direction", directionText());
                telemetry.addData("Total travel", "%.0f° (right stop %+.1f° .. left stop %+.1f°)",
                        Math.abs(leftStopDeg - rightStopDeg), rightStopDeg, leftStopDeg);
                telemetry.addLine();
                telemetry.addLine("CHECK: the angle below uses the NEW numbers. Point the turret front (0),");
                telemetry.addLine("90 left (+90), 90 right (-90). Off by more than ~2°? press BACK and redo.");
                telemetry.addData("ANGLE (new numbers)", "%+.1f°", angleDeg());
                break;
        }
        telemetry.addLine();
        telemetry.addData("Encoder", "%.3f V", volts);
        telemetry.addLine("Drive: gamepad1 LEFT STICK X (RIGHT TRIGGER = slow) | BACK = start over");
        telemetry.addLine("Stick LEFT should turn the turret LEFT. If it's backwards, SERVO_REVERSED is flipped.");
        telemetry.update();
    }

    private String pasteRatio() {
        double revs = Math.abs(degPerVolt) * FULL_TURN_VOLTS / 360.0;
        return String.format(Locale.US, "TURRET_REVS_PER_SERVO_REV = %.4f;   (was %.4f)", revs,
                AxonEncoder.TURRET_REVS_PER_SERVO_REV);
    }

    /** MAX = the higher stop (left, +), MIN = the lower (right, -), whichever step they were marked in. */
    private String pasteStops() {
        double hi = Math.max(leftStopDeg, rightStopDeg), lo = Math.min(leftStopDeg, rightStopDeg);
        return String.format(Locale.US, "MAX_DEG = %.1f;  MIN_DEG = %.1f;   (was %.1f / %.1f)",
                Math.floor(hi * 10) / 10, Math.ceil(lo * 10) / 10, AryanAxonTurret.MAX_DEG, AryanAxonTurret.MIN_DEG);
    }

    /** The right stop must read lower (more negative) than the left stop. If not, a step went the other way. */
    private boolean stopsSwapped() {
        return rightStopDeg > leftStopDeg;
    }

    /** The code reads LEFT as the voltage going DOWN (MIRRORED = false). */
    private String directionText() {
        boolean leftIsDown = degPerVolt < 0;
        boolean codeExpectsDown = !AryanAxonTurret.MIRRORED;
        return leftIsDown == codeExpectsDown ? "OK - matches the code"
                : "OPPOSITE of the code - tell the programmer (MIRRORED / encoder sign)";
    }

    // ======================= ENCODER / DRIVE =======================
    private void readEncoder() {
        volts = encoder.getVoltage();
        if (!Double.isNaN(lastVolts)) {
            double dv = volts - lastVolts;
            if (dv > FULL_TURN_VOLTS / 2) dv -= FULL_TURN_VOLTS;   // wrapped 0 -> 3.3
            if (dv < -FULL_TURN_VOLTS / 2) dv += FULL_TURN_VOLTS;  // wrapped 3.3 -> 0
            sinceFrontVolts += dv;
        }
        lastVolts = volts;
    }

    /** Degrees from the FRONT mark, + = left. NaN until step 2 is done. */
    private double angleDeg() {
        return Double.isNaN(degPerVolt) ? Double.NaN : sinceFrontVolts * degPerVolt;
    }

    private void drive() {
        double stick = -gamepad1.left_stick_x; // stick LEFT = turret LEFT (+)
        if (Math.abs(stick) < 0.05) stick = 0;
        double max = gamepad1.right_trigger > 0.5 ? FINE_POWER : DRIVE_POWER;
        double power = stick * max;
        // the Axon ignores tiny powers: push any real command past its deadband
        if (power > 0) power += AxonTurretController.KS_LEFT;
        if (power < 0) power -= AxonTurretController.KS_RIGHT;
        servo.setPower(power);
    }

    private void restart() {
        step = 1;
        degPerVolt = Double.NaN;
        rightStopDeg = leftStopDeg = Double.NaN;
        sinceFrontVolts = 0;
    }
}
