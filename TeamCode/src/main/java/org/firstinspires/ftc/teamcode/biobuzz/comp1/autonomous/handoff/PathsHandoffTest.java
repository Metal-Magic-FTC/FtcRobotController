package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.handoff;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** The sample path: bottom of the field facing up -> top-left, facing 180, heading turns linearly on the way. */
public class PathsHandoffTest {

    private static final PoseFactory DEG = PoseFactory.degrees();

    public static final Pose START = DEG.of(52.5294, 7.4849, 90);
    public static final Pose END = DEG.of(10.6165, 95.9302, 180);

    public Path path1() {
        return Paths.line(START, END).linear(START, END);
    }
}
