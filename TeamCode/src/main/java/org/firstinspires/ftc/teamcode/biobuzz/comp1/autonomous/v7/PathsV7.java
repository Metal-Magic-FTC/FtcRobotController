package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v7;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Auto V7 paths (RED). Field: +X toward the blue wall, +Y away from the audience, heading 0 = +X, CCW positive.
 *
 *   start (53, 8)  --path1-->  audience corner (5, 10.5)            intake (ramp UP, floor balls)
 *                  --path2-->  GARDEN shooting spot (64, 132)       shoot
 *                  --path3-->  in front of the FLOWER (47, 118)
 *                  --intoFlower (slow, straight)--> FLOWER (47, 130) intake + shoot (ramp DOWN)
 *                  --path5-->  corner (24, 46.5)
 *                  --path6 (straight)--> wall FLOWER (7, 46.5)      intake (ramp DOWN)
 *                  --path7-->  in front of the FLOWER (47, 118)     last shot
 *                  --park-->   (13.4, 96.2)
 *
 * No path turns exactly 180 deg (that has no "shorter way", so the turn direction would be a coin flip).
 */
public class PathsV7 {

    private static final PoseFactory P = PoseFactory.degrees();

    /** Start: against the audience wall, facing the HIVE (+Y) so the Limelight can watch it tip. */
    public static final Pose start = P.of(53, 8, 90);

    // Path 1: start -> audience corner. 269 (not 270) so the 90 -> 269 turn always goes the same way (through 180).
    private final Pose p1Control = P.of(30, 35, 0);
    private final Pose p1End = P.of(5, 10.5, 269);

    // Path 2: corner -> GARDEN shooting spot. 269 -> 91 turns back through 180 (same way it came).
    private final Pose p2Control = P.of(15, 84, 0);
    private final Pose p2End = P.of(64, 132, 91);

    // Path 3: GARDEN spot -> lined up in front of the FLOWER, coming in heading +Y
    private final Pose p3Control = P.of(50, 100, 0);
    private final Pose flowerStart = P.of(47, 118, 90);
    /** ~1 in INSIDE the FLOWER: the robot can't reach it, so it is driven with runPathUntilStalled. */
    private final Pose flowerEnd = P.of(47, 130, 90);

    // Path 5: FLOWER -> corner
    private final Pose p5Control = P.of(26.5, 95, 0);
    private final Pose p5End = P.of(24, 46.5, 180);

    // Path 6: corner -> straight into the wall FLOWER (past its face, also driven with runPathUntilStalled)
    private final Pose p6End = P.of(7, 46.5, 180);

    // Park: from the last shooting spot (flowerStart). Stays at y >= 96, above the red HIVE frame (y 52..92).
    private final Pose parkEnd = P.of(13.400270105717619, 96.15005452351028, 125);

    /** start -> audience corner */
    public Path path1() {
        return Paths.curve(start, p1Control, p1End).linear(start, p1End);
    }

    /** audience corner -> GARDEN shooting spot */
    public Path path2() {
        return Paths.curve(p1End, p2Control, p2End).linear(p1End, p2End);
    }

    /** GARDEN shooting spot -> in front of the FLOWER (full speed) */
    public Path path3() {
        return Paths.curve(p2End, p3Control, flowerStart).linear(p2End, flowerStart);
    }

    /** Straight into the FLOWER (run slow, stops when stalled) */
    public Path intoFlower() {
        return Paths.line(flowerStart, flowerEnd).constant(flowerEnd);
    }

    /** FLOWER -> corner */
    public Path path5() {
        return Paths.curve(flowerEnd, p5Control, p5End).linear(flowerEnd, p5End);
    }

    /** corner -> straight into the wall FLOWER */
    public Path path6() {
        return Paths.line(p5End, p6End).constant(p6End);
    }

    /** wall FLOWER -> in front of the FLOWER (last shooting spot; stops short, nothing to ram) */
    public Path path7() {
        return Paths.curve(p6End, p5Control, flowerStart).linear(p6End, flowerStart);
    }

    /** last shooting spot -> park */
    public Path park() {
        return Paths.line(flowerStart, parkEnd).linear(flowerStart, parkEnd);
    }
}
