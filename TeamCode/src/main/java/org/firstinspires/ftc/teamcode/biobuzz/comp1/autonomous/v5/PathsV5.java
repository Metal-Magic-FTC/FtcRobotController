package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v5;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Auto V5 paths, from the Pedro visualizer file "yeehw.pp (2).json" (6 paths: path 1, the straight "into FLOWER"
 * path, then paths 2-5).
 * Headings use the shortest turn between each path's start and end heading.
 */
public class PathsV5 {

    private static final PoseFactory P = PoseFactory.degrees();

    /** Start: far wall, facing the audience (path 1 starts at 270 deg). */
    public static final Pose start = P.of(29.013237173950344, 133.65237908759272, 270);

    // Path 1: start -> lined up in front of the far wall FLOWER
    private final Pose p1Control = P.of(40.517118724559076, 95.93889359814143, 0);
    private final Pose p1End = P.of(46.28117732777482, 118.34665532118966, 89);

    // Into FLOWER: straight line from path 1's end into the far wall FLOWER, heading 90 the whole way
    private final Pose flowerStart = P.of(46.28117732777482, 118.34665532118966, 90);
    // 2.5 in LESS into the FLOWER than the visualizer file (was y 132.02; then 131.02)
    private final Pose flowerEnd = P.of(46.25694878055792, 129.52465628887364, 90);

    // Path 2: far wall FLOWER -> red wall FLOWER
    private final Pose p2Start = P.of(46.25694878055792, 129.52465628887364, 90); // = flowerEnd
    private final Pose p2Control1 = P.of(21.792584664260925, 104.98035748057424, 0);
    private final Pose p2Control2 = P.of(30.42738765590081, 43.80518360705265, 0);
    // 0.5 in FURTHER into the red wall FLOWER than the visualizer file (was x 15.41; the robot faces -x / 180 there),
    // and 2 in toward the TOP of the field (+y; was y 46.65)
    private final Pose p2End = P.of(14.91323181299063, 48.64537359200992, 180);

    // Path 3: red wall FLOWER -> shooting spot
    private final Pose p3Control = P.of(31.753651193615646, 49.04438180394235, 0);
    private final Pose p3End = P.of(43.55600787593538, 14.755595961245977, 180);

    // Path 4: shooting spot -> corner, intaking the last balls on the way. From "yeehw.pp (4).json": along the
    // audience wall, heading 180 the whole way (end 1 in further into the corner than that file's x 11.21)
    private final Pose p4Control = P.of(41.476549378554026, 4.775367375574479, 0);
    private final Pose p4End = P.of(10.212752873948828, 5.779273285826274, 180);

    // Path 5: corner -> back to the shooting spot (path 3's end), the same curve as path 4 driven backwards

    // Park: shooting spot -> park (end from "yeehw.pp (2).json"). Two control points keep the robot to the LEFT
    // (x <= ~33) so it clears the red HIVE's metal frame, which starts around x = 47, y = 52..92 (manual 9-8).
    private final Pose parkControl1 = P.of(32.0, 30.0, 0);
    private final Pose parkControl2 = P.of(22.0, 72.0, 0);
    private final Pose parkEnd = P.of(13.400270105717619, 96.15005452351028, 125);

    /** Start -> lined up in front of the far wall FLOWER. */
    public Path path1() {
        return Paths.curve(start, p1Control, p1End).linear(start, p1End);
    }

    /** Straight into the far wall FLOWER (run it slower - see AutoV5.INTO_FLOWER_SPEED). */
    public Path intoFlower() {
        return Paths.line(flowerStart, flowerEnd).constant(flowerEnd);
    }

    /** Far wall FLOWER -> red wall FLOWER. */
    public Path path2() {
        return Paths.curve(p2Start, p2Control1, p2Control2, p2End).linear(p2Start, p2End);
    }

    /** Red wall FLOWER -> shooting spot (heading stays 180). */
    public Path path3() {
        return Paths.curve(p2End, p3Control, p3End).constant(p3End);
    }

    /** Shooting spot -> corner along the audience wall (heading stays 180). */
    public Path path4() {
        return Paths.curve(p3End, p4Control, p4End).constant(p4End);
    }

    // path4 split at t = 0.746 (robot at ~(24.2, 6.0), where it reaches the corner balls), same curve exactly
    private final Pose p4SplitControlA = P.of(42.0043, 7.3083, 0);
    private final Pose p4Split = P.of(24.2024, 5.9772, 180);
    private final Pose p4SplitControlB = P.of(18.1475, 5.5245, 0);

    /** First part of path 4: shooting spot -> just before the corner balls. */
    public Path path4Approach() {
        return Paths.curve(p3End, p4SplitControlA, p4Split).constant(p4Split);
    }

    /** Second part of path 4: through the corner balls -> corner (run slowly). */
    public Path path4Intake() {
        return Paths.curve(p4Split, p4SplitControlB, p4End).constant(p4End);
    }

    /** Corner -> back to the shooting spot after the second FLOWER (path 3's end), path 4 in reverse. */
    public Path path5() {
        return Paths.curve(p4End, p4Control, p3End).constant(p3End);
    }

    /** Shooting spot -> park, after the last shots. */
    public Path park() {
        return Paths.curve(p3End, parkControl1, parkControl2, parkEnd).linear(p3End, parkEnd);
    }
}
