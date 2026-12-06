package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Auto V6 paths (RED). Field: +X toward the blue wall, +Y away from the audience, heading 0 = +X, CCW positive.
 * Headings use the shortest turn between each path's start and end heading.
 */
public class PathsV6 {

    private static final PoseFactory P = PoseFactory.degrees();

    /** Start: against the audience wall, facing +Y (90 deg) toward the HIVE. */
    public static final Pose start = P.of(53, 8, 90);

    // Path 1: start -> GARDEN (audience-side corner; the end is past the walls, so it is driven until stalled)
    private final Pose p1Control = P.of(30, 35, 0);
    private final Pose p1End = P.of(5, 10.5, 270);

    // Path 2: GARDEN -> shooting spot 2. Swings out into the open first (the old route's corner hit the wall FLOWER
    // at (3.6, 46.5) about 1/5 of the way), up the left lane between the wall FLOWER and the red HIVE, across the gap
    // between the HIVE (frame to y ~92) and the FLOWER (face at y ~137), then into spot 2. Robot edges clear the wall
    // FLOWER by ~5.2 in, the HIVE by ~5.3 in, the FLOWER by ~5.6 in (16.5 in robot, either turn direction).
    private final Pose p2Control1 = P.of(42, 24, 0);
    private final Pose p2Control2 = P.of(27, 46, 0);
    private final Pose p2Control3 = P.of(24, 99, 0);
    private final Pose p2Control4 = P.of(18, 133, 0);
    private final Pose p2Control5 = P.of(65, 109, 0);

    private final Pose p2End = P.of(70, 128, 90); // was (64, 132), (66, 132), (68, 128): moved away from the FLOWER

    // Path 3: shooting spot 2 -> into the FLOWER (end is ~1 in inside the FLOWER, so it is driven until stalled)
    private final Pose p3Control = P.of(55, 95, 0);
    private final Pose p3End = P.of(47, 130, 90);
    // Path 3 is split: full speed to 10 in below the FLOWER, then a slow straight push into it
    private final Pose p3Approach = P.of(47, 120, 90);
    // Path 7: control point 10 in straight behind the wall FLOWER spot, so it pulls straight back out first
    private final Pose p7BackOut = P.of(20, 47.5, 0); // was x 19: moved with p6End

    // Control point shared by path 5 and path 7
    private final Pose p5Control = P.of(26.5, 95, 0);

    // Path 5 end: corner, lined up with the wall FLOWER
    private final Pose p5End = P.of(24, 47.5, 180); // was y 46.5: 1 in to the robot's right


    // Path 6 end: 2 in further from the wall FLOWER than before (was x = 7, which rammed into it)
    private final Pose p6End = P.of(10, 47.5, 180); // was y 46.5: 1 in to the robot's right; was x 9

    // Park: a straight line from wherever the robot is. From the last shooting spot (47, 130) it stays well left of /
    // above the red HIVE's frame (x >= 47, y = 52..92) and below the FLOWER. 12 in to the robot's right (heading
    // 125 -> right is 35 deg) of the old spot (13.4, 96.15) from "yeehw.pp (2).json".
    private final Pose parkEnd = P.of(23.23, 103.03, 125);

    /*start to garden*/
    public Path path1() {
        return Paths.curve(start, p1Control, p1End).linear(start, p1End);
    }

    /* garden to shoot2  */
    public Path path2() {
        return Paths.curve(p1End, p2Control1, p2Control2, p2Control3, p2Control4, p2Control5, p2End)
                .linear(p1End, p2End);
    }
    /* shoot2 to flower  */
    public Path path3Fast() {
        return Paths.curve(p2End, p3Control, p3Approach).constant(p3End);
    }

    /* last 10 in straight into the FLOWER (driven slowly until stalled) */
    public Path path3Slow() {
        return Paths.line(p3Approach, p3End).constant(p3End);
    }

    /* FLOWER to corner (there is no path 4: the robot goes straight from the FLOWER to the corner) */
    public Path path5() {
        return Paths.curve(p3End, p5Control, p5End).linear(p3End, p5End);
    }

    /* corner to wall FLOWER */
    public Path path6() {
        return Paths.line(p5End, p6End).constant(p6End); // straight: curve() needs a control point
    }
    /* wall FLOWER to the path 3 FLOWER spot (last shots) */
    public Path path7() {
        return Paths.curve(p6End, p7BackOut, p5Control, p3End).linear(p6End, p3End);
    }


    /** Straight line from the robot's current pose to the park spot, turning to 125 deg on the way. */
    public Path parkFrom(Pose from) {
        return Paths.line(from, parkEnd).linear(from, parkEnd);
    }
}
