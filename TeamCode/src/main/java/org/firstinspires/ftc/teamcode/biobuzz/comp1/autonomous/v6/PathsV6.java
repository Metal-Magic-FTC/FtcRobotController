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

    // Shooting spot 2 must be on OUR half (x < 72): facing 90 the robot is 16 in wide (8 each side of center), so
    // x 63 puts its right side at 71, 1 in short of the line. (x 74 / 70 had it 10 / 6 in into the opponents' half.)
    private final Pose p2End = P.of(63, 128, 90);

    // Path 3: shooting spot 2 -> into the FLOWER (end is ~1 in inside the FLOWER, so it is driven until stalled)
    private final Pose p3Control = P.of(55, 95, 0);
    private final Pose p3End = P.of(47, 130, 90);
    // Path 3 is split: full speed to 10 in below the FLOWER, then a slow straight push into it
    private final Pose p3Approach = P.of(47, 120, 90);
    // Path 7: control point 10 in straight behind the wall FLOWER spot, so it pulls straight back out first
    private final Pose p7BackOut = P.of(19, 47.5, 0);

    // Control point shared by path 5 and path 7
    private final Pose p5Control = P.of(26.5, 95, 0);

    // Path 5 end: corner, lined up with the wall FLOWER
    private final Pose p5End = P.of(24, 47.5, 180); // was y 46.5: 1 in to the robot's right


    // Path 6 end: 2 in further from the wall FLOWER than before (was x = 7, which rammed into it)
    private final Pose p6End = P.of(10, 47.5, 180); // was y 46.5: 1 in to the robot's right

    // Park (end from "yeehw.pp (2).json"): a straight line from wherever the robot is. From the last shooting spot
    // (47, 130) it stays well left of / above the red HIVE's frame (x >= 47, y = 52..92) and below the FLOWER.
    private final Pose p7End = P.of(30, 135, 270);
    // Facing 125 deg the robot sits diagonally: its corner reaches 11.3 in from its center (not 8). x 15 leaves ~3.7 in
    // between that corner and the left wall (x 6 / 8 / 11 all put the corner into the wall).
    private final Pose parkEnd = P.of(15, 115, 125);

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
        return Paths.curve(p6End, p7BackOut, p5Control, p7End).linear(p6End, p7End);
    }


    // ======================= AutoV7 (shoot the GARDEN balls into the BOTTOM cell) =======================
    /** AutoV7's shooting spot after the GARDEN: AutoV5's tested bottom-half shooting spot (its path 3 end). */
    public static final Pose BOTTOM_SHOT = P.of(43.55600787593538, 14.755595961245977, 180);
    // Up the left side of the field, well left of the red HIVE frame (x >= 46, y 50 .. 92), to below the FLOWER
    private final Pose v7UpControl1 = P.of(20, 30, 0);  // >= 5.5 in from the HIVE frame the whole way
    private final Pose v7UpControl2 = P.of(18, 125, 0);

    /** AutoV7: GARDEN (corner) -> AutoV5's bottom shooting spot, straight along the audience wall. */
    public Path gardenToBottomShot() {
        return Paths.line(p1End, BOTTOM_SHOT).linear(p1End, BOTTOM_SHOT);
    }

    /** AutoV7: bottom shooting spot -> just below the FLOWER (path 3's approach point), up the left side. */
    public Path bottomShotToFlower() {
        return Paths.curve(BOTTOM_SHOT, v7UpControl1, v7UpControl2, p3Approach).linear(BOTTOM_SHOT, p3Approach);
    }

    /** AutoV8: AutoV5's park spot (end of the Far auto), next to the red HIVE frame on the left side, facing 125 deg. */
    private final Pose v5ParkEnd = P.of(13.400270105717619, 96.15005452351028, 125);

    /** AutoV8: straight line from the robot's current pose (the last shooting spot) to AutoV5's park spot. */
    public Path parkToV5Spot(Pose from) {
        return Paths.line(from, v5ParkEnd).linear(from, v5ParkEnd);
    }

    /** Straight line from the robot's current pose to the park spot, turning to 125 deg on the way. */
    public Path parkFrom(Pose from) {
        return Paths.line(from, parkEnd).linear(from, parkEnd);
    }
}
