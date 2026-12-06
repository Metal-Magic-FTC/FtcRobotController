package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * AUTO V7 (RED): exactly the Close auto (AutoV6) EXCEPT step 3. After intaking at the GARDEN (corner), it does NOT
 * drive to the top of the field to shoot into the TOP cell: it shoots those balls into the BOTTOM cell (same side of
 * the HIVE) from AutoV5's tested bottom shooting spot (43.6, 14.8), so we score first and get the first tip. Then it
 * drives up the left side to just below the FLOWER and carries on exactly like AutoV6 (FLOWER, wall FLOWER, last
 * shots, park). Everything else is AutoV6's code, so AutoV6 changes apply here too.
 */
@Autonomous(name = "!!! DCI2 AUTO CLOSE V7 RED", group = "BioBuzz")
public class AutoV7 extends AutoV6 {

    /**
     * AutoV6's AIM_* trims add up to -3 deg on every shot (tuned for AutoV6's spots); AutoV5 shoots from this spot with
     * no correction. +3 cancels them so this shot aims like AutoV5's. Re-tune here if it misses.
     */
    private static final double BOTTOM_SHOT_AIM_OFFSET_DEG = 3.0;

    private Path toBottomShot, bottomShotToFlower;

    @Override
    protected void buildStep3Paths(PathsV6 paths) {
        toBottomShot = paths.gardenToBottomShot();
        bottomShotToFlower = paths.bottomShotToFlower();
    }

    @Override
    protected void shootGardenBallsThenGoToFlower() {
        shotLaunchScale = SECOND_LAUNCH_SCALE;                           // same 3% slower second shot as AutoV6
        runPath(toBottomShot, "3. GARDEN -> bottom shooting spot");
        aimOffsetDeg = BOTTOM_SHOT_AIM_OFFSET_DEG;
        holdFor(SECOND_SHOT_PAUSE_SEC, "3. Settling before the bottom-cell shots");
        shoot("3. Shooting into the BOTTOM cell (first tip)");
        aimOffsetDeg = 0;
        shotLaunchScale = 1.0;
        flowerServo.setPosition(RAMP_DOWN);                              // FLOWER ramp DOWN to pull balls out
        runPath(bottomShotToFlower, "4. Bottom spot -> below the FLOWER");
    }
}
