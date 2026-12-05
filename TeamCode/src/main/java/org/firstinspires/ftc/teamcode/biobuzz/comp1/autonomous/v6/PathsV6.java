package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v6;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Auto V5 paths, from the Pedro visualizer file "yeehw.pp (2).json" (6 paths: path 1, the straight "into FLOWER"
 * path, then paths 2-5).
 * Headings use the shortest turn between each path's start and end heading.
 */
public class PathsV6 {

    private static final PoseFactory P = PoseFactory.degrees();

    /** Start: far wall, facing the audience (path 1 starts at 270 deg). */
    public static final Pose start = P.of(53, 8, 90);

    // Path 1: start -> lined up in front of the far wall FLOWER
    private final Pose p1Control = P.of(30, 35, 0);
    private final Pose p1End = P.of(10, 10, 270);

    // Path 2: far wall FLOWER -> red wall FLOWER
    private final Pose p2Control1 = P.of(15, 84, 0);

    // 1 in FURTHER into the red wall FLOWER than the visualizer file (was x 15.41; the robot faces -x / 180 there)
    private final Pose p2End = P.of(64, 132, 90);

    // Path 3: red wall FLOWER -> shooting spot
    private final Pose p3Control = P.of(55, 95, 0);
    private final Pose p3End = P.of(47, 130, 90);

    // Path 4: shooting spot -> corner (intake the corner balls on the way)
    private final Pose p5Control = P.of(26.5, 95, 0);

    private final Pose p5End = P.of(24, 46.5, 180);

    private final Pose p6Control = P.of(26.5, 95, 0);

    private final Pose p6End = P.of(24, 46.5, 180);

    // Path 5: corner -> back to the shooting spot (path 3's end), the same curve as path 4 driven backwards

    // Park: shooting spot -> park (end from "yeehw.pp (2).json"). Two control points keep the robot to the LEFT
    // (x <= ~33) so it clears the red HIVE's metal frame, which starts around x = 47, y = 52..92 (manual 9-8).
    private final Pose parkControl1 = P.of(32.0, 30.0, 0);
    private final Pose parkControl2 = P.of(22.0, 72.0, 0);
    private final Pose parkEnd = P.of(13.400270105717619, 96.15005452351028, 125);

    /*start to garden*/
    public Path path1() {
        return Paths.curve(start, p1Control, p1End).linear(start, p1End);
    }

    /* garden to shoot2  */
    public Path path2() {
        return Paths.curve(p1End, p2Control1, p2End).linear(p1End, p2End);
    }
    /* shoot2 to flower  */
    public Path path3() {
        return Paths.curve(p2End, p3Control, p3End).constant(p3End);
    }

    /* flower to short  */
    public Path path4() {
        return Paths.curve(p3End, p3Control, p2End).linear(p3End, p2End);
    }

    public Path path5() {
        return Paths.curve(p3End, p5Control, p5End).linear(p3End, p5End);
    }

    public Path path6() {
        return Paths.curve(p5End, , ).linear(p5End, p3End);
    }
    public Path path7() {
        return Paths.curve(p5End, p5Control, p3End).linear(p5End, p3End);
    }


    /** Shooting spot -> park, after the last shots. */
    public Path park() {
        return Paths.curve(p3End, parkControl1, parkControl2, parkEnd).linear(p3End, parkEnd);
    }
}
