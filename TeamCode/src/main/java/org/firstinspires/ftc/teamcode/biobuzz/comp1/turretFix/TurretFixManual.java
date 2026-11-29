package org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretConstants;

/**
 * TURRET FIX - MANUAL: turn the turret by hand control and read its position and limits in ENCODER TICKS.
 *   NEGATIVE ticks = CLOCKWISE (turret toward robot RIGHT), POSITIVE = COUNTER-CLOCKWISE (toward robot LEFT),
 *   seen from above. 0 = where the turret was at INIT (point it out the robot FRONT first).
 *
 * The motor is driven directly at LOW power, so the coded limits do NOT stop it by default - that way you can find
 * the real stops even if TurretConstants is wrong. Go slowly near the ends. X turns the coded hard limits on.
 *
 * Check the direction first: stick LEFT (or push the turret toward robot LEFT by hand) must make the ticks go UP.
 * If they go down, TurretConstants.TURRET_REVERSED is wrong.
 *
 * gamepad1
 *   left stick X  - turn (left = counter-clockwise = +ticks)      right bumper (hold) - faster
 *   A             - make the current position 0 (turret pointing out the FRONT)
 *   B             - clear the min / max seen
 *   X             - coded hard limits on / off (off at start)
 */
@TeleOp(name = "Turret Fix - Manual + Limits", group = "Turret Fix")
public class TurretFixManual extends LinearOpMode {

    private static final double SLOW_POWER = 0.2;
    private static final double FAST_POWER = 0.4;
    private static final double STICK_DEADBAND = 0.08;

    private DcMotorEx motor;

    @Override
    public void runOpMode() {
        motor = hardwareMap.get(DcMotorEx.class, TurretConstants.TURRET_MOTOR_NAME);
        motor.setDirection(TurretConstants.TURRET_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        zero();

        long hardMin = TurretFixOdoAim.degToTicks(TurretConstants.HARD_MIN_DEG);
        long hardMax = TurretFixOdoAim.degToTicks(TurretConstants.HARD_MAX_DEG);
        int minSeen = 0, maxSeen = 0;
        boolean limitsOn = false;

        while (opModeInInit()) {
            telemetry.addLine("Turret pointing out the robot FRONT? That becomes 0 ticks.");
            telemetry.addData("Turret", "%d ticks", motor.getCurrentPosition());
            telemetry.update();
        }

        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) {
                zero();
                minSeen = maxSeen = 0;
            }
            if (gamepad1.bWasPressed()) minSeen = maxSeen = motor.getCurrentPosition();
            if (gamepad1.xWasPressed()) limitsOn = !limitsOn;

            int ticks = motor.getCurrentPosition();
            minSeen = Math.min(minSeen, ticks);
            maxSeen = Math.max(maxSeen, ticks);

            double stick = -gamepad1.left_stick_x; // stick left = counter-clockwise = + ticks
            double power = Math.abs(stick) < STICK_DEADBAND ? 0
                    : stick * (gamepad1.right_bumper ? FAST_POWER : SLOW_POWER);
            boolean blocked = false;
            if (limitsOn && ((power > 0 && ticks >= hardMax) || (power < 0 && ticks <= hardMin))) {
                power = 0;
                blocked = true;
            }
            motor.setPower(power);

            telemetry.addLine("NEGATIVE = clockwise (robot RIGHT)   POSITIVE = counter-clockwise (robot LEFT)");
            telemetry.addData("TURRET", "%+d ticks   (%+.1f°)", ticks, TurretConstants.ticksToDeg(ticks));
            telemetry.addData("Furthest seen", "clockwise %+d ticks  |  counter-clockwise %+d ticks  (B clears)",
                    minSeen, maxSeen);
            telemetry.addData("Travel seen", "%d ticks (%.1f°)", maxSeen - minSeen,
                    TurretConstants.ticksToDeg(maxSeen - minSeen));
            telemetry.addLine("--- LIMITS IN THE CODE (TurretConstants, same as BioBuzz TeleOp) ---");
            telemetry.addData("Physical stops", "%+d .. %+d ticks",
                    TurretFixOdoAim.degToTicks(TurretConstants.PHYSICAL_MIN_DEG),
                    TurretFixOdoAim.degToTicks(TurretConstants.PHYSICAL_MAX_DEG));
            telemetry.addData("Hard limits (power cut)", "%+d .. %+d ticks", hardMin, hardMax);
            telemetry.addData("Auto aim range", "%+d .. %+d ticks",
                    TurretFixOdoAim.degToTicks(TurretConstants.MIN_DEG), TurretFixOdoAim.degToTicks(TurretConstants.MAX_DEG));
            telemetry.addData("Room left", "clockwise %d ticks | counter-clockwise %d ticks",
                    ticks - hardMin, hardMax - ticks);
            telemetry.addData("Coded limits (X)", limitsOn ? (blocked ? "ON - BLOCKED at a limit" : "ON") : "OFF - go slowly near the ends");
            telemetry.addData("Power", "%.2f  (RB = faster)", power);
            telemetry.update();
        }
        motor.setPower(0);
    }

    private void zero() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
}
