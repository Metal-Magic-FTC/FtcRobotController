package org.firstinspires.ftc.teamcode.biobuzz.comp1.autonomous.v5;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Auto V5 paths, BLUE: EXACTLY the red paths (PathsV5) mirrored across the field center line x = 72. Nothing but
 * the field positions changes:
 *   blue x = 144 - red x,   y unchanged,   blue heading = 180 - red heading.
 * Each pose below says which red pose it is (PathsV5, same field-note numbers), so if a red pose is retuned, mirror
 * it the same way here.
 *
 * Field frame is the same as the red auto: origin = red audience corner, +X toward the BLUE alliance wall, heading
 * 0 = +X, counter-clockwise positive. Mirroring about x = 72 keeps every Y (the HIVE pivot line is y = 72), so the
 * FLOWERs, the HIVE cells and the corner are all in the mirrored place.
 *
 * Headings use the shortest turn between each path's start and end heading.
 */
public class PathsV5Blue {

    private static final PoseFactory P = PoseFactory.degrees();

    /** Start: far wall on the BLUE side, facing the audience (path 1 starts at 270 deg, same as red). */
    public static final Pose start = P.of(114.98676282604966, 133.65237908759272, 270);

    // Path 1: start -> lined up in front of the far wall FLOWER          (red: 40.517, 95.939 / 46.281, 118.347, 89)
    private final Pose p1Control = P.of(103.48288127544092, 95.93889359814143, 180);
    private final Pose p1End = P.of(97.71882267222518, 118.34665532118966, 91);

    // Into FLOWER: straight line from path 1's end into the far wall FLOWER, heading 90 the whole way
    private final Pose flowerStart = P.of(97.71882267222518, 118.34665532118966, 90);
    // 1 in LESS into the FLOWER than the visualizer file (red: y 131.02465)
    private final Pose flowerEnd = P.of(97.74305121944208, 131.02465628887364, 90);

    // Path 2: far wall FLOWER -> blue wall FLOWER                        (red: 21.793, 104.980 / 30.427, 43.805 /
    //                                                                          14.413, 46.645, 180)
    private final Pose p2Start = P.of(97.74305121944208, 131.02465628887364, 90); // = flowerEnd
    private final Pose p2Control1 = P.of(122.20741533573908, 104.98035748057424, 180);
    private final Pose p2Control2 = P.of(113.57261234409919, 43.80518360705265, 180);
    // 1 in FURTHER into the blue wall FLOWER than the visualizer file (the robot faces +x / 0 there)
    private final Pose p2End = P.of(129.58676818700937, 46.64537359200992, 0);

    // Path 3: blue wall FLOWER -> shooting spot                          (red: 31.754, 49.044 / 43.556, 14.756, 180)
    private final Pose p3Control = P.of(112.24634880638435, 49.04438180394235, 180);
    private final Pose p3End = P.of(100.44399212406462, 14.755595961245977, 0);

    // Path 4: shooting spot -> corner (intake the corner balls on the way) (red: 36.585, 37.141 / 2.997, 25.146 /
    //                                                                       5.707, 10.892, 270)
    private final Pose p4Control1 = P.of(107.41520804026554, 37.14051959916381, 180);
    private final Pose p4Control2 = P.of(141.00315889985123, 25.146116705573554, 180);
    private final Pose p4End = P.of(138.2931659754408, 10.892003897358878, 270);

    // Path 5: corner -> back to the shooting spot (path 3's end), the same curve as path 4 driven backwards

    // Park: shooting spot -> park. Two control points keep the robot to the RIGHT
    // (x >= ~111) so it clears the BLUE HIVE's metal frame, which starts around x = 144 - 47 = 97, y = 52..92 - the
    // mirror of the red note (manual 9-8).
    private final Pose parkControl1 = P.of(112.0, 30.0, 180);
    private final Pose parkControl2 = P.of(122.0, 72.0, 180);
    private final Pose parkEnd = P.of(130.59972989428238, 96.15005452351028, 55);

    /** Start -> lined up in front of the far wall FLOWER. */
    public Path path1() {
        return Paths.curve(start, p1Control, p1End).linear(start, p1End);
    }

    /** Straight into the far wall FLOWER (run it slower - see AutoV5Blue.INTO_FLOWER_SPEED). */
    public Path intoFlower() {
        return Paths.line(flowerStart, flowerEnd).constant(flowerEnd);
    }

    /** Far wall FLOWER -> blue wall FLOWER. */
    public Path path2() {
        return Paths.curve(p2Start, p2Control1, p2Control2, p2End).linear(p2Start, p2End);
    }

    /** Blue wall FLOWER -> shooting spot (heading stays 0). */
    public Path path3() {
        return Paths.curve(p2End, p3Control, p3End).constant(p3End);
    }

    /** Shooting spot -> corner. */
    public Path path4() {
        return Paths.curve(p3End, p4Control1, p4Control2, p4End).linear(p3End, p4End);
    }

    /** Corner -> back to the shooting spot after the second FLOWER (path 3's end), path 4 in reverse. */
    public Path path5() {
        return Paths.curve(p4End, p4Control2, p4Control1, p3End).linear(p4End, p3End);
    }

    /** Shooting spot -> park, after the last shots. */
    public Path park() {
        return Paths.curve(p3End, parkControl1, parkControl2, parkEnd).linear(p3End, parkEnd);
    }
}
