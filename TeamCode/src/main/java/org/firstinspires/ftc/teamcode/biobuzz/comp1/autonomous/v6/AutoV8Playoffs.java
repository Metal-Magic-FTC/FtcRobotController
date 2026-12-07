package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * AUTO V8 PLAYOFFS (RED): exactly AutoV7, except the PARK. After the last shots it parks where the Far auto (AutoV5)
 * ends: (13.4, 96.2) facing 125 deg, on the left side next to the red HIVE frame, instead of V6 / V7's (15, 115).
 * Everything else is AutoV7's (and AutoV6's) code, so changes there apply here too.
 */
@Autonomous(name = "!!! DCI2 AUTO CLOSE V8 PLAYOFFS RED", group = "BioBuzz")
public class AutoV8Playoffs extends AutoV7 {
    @Override
    protected Path parkPath(PathsV6 paths, Pose from) {
        return paths.parkToV5Spot(from);
    }
}
