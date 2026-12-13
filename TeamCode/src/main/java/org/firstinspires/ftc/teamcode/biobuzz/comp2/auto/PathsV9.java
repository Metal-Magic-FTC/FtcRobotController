package org.firstinspires.ftc.teamcode.biobuzz.comp2.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Auto V9 paths (RED): V6's paths with V8's park spot, plus V7's bottom-cell shot for when the TOP cell is down.
 * Field: +X toward the blue wall, +Y away from the audience, heading 0 = +X, CCW positive.
 * Headings use the shortest turn between each path's start and end heading.
 */
public class PathsV9 {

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
    // V9 parks where V8 and the Far auto (V5) do: next to the red HIVE frame on the left side, facing 125 deg.
    private final Pose parkEnd = P.of(13.400270105717619, 96.15005452351028, 125);

    /*start to garden*/
    public Path path1() {
        return Paths.curve(start, p1Control, p1End).linear(start, p1End);
    }

    /* garden to shoot2  */
    public Path path2() {
        return Paths.curve(p1End, p2Control1, p2Control2, p2Control3, p2Control4, p2Control5, p2End)
                .heading((curve, t) -> p2Heading(t));
    }

    /**
     * Path 2's heading. V6 turned past the red wall (270 -> 180 -> 90), so the camera never saw the HIVE. V9 turns the
     * other way: it faces the HIVE (LOOK_HEADING_DEG) while driving up the left lane, about y 25 to 70, so the camera
     * can read which cell is up, then turns on to 90. Same curve, same end. Robot edges stay >= 6 in from the HIVE
     * frame and >= 2 in from everything else.
     */
    private static final double LOOK_HEADING_DEG = 40, LOOK_START_T = 0.18, LOOK_END_T = 0.34, TURN_DONE_T = 0.80;

    private static double p2Heading(double t) {
        return Math.toRadians(-90 + (LOOK_HEADING_DEG + 90) * smooth(t / LOOK_START_T)
                + (90 - LOOK_HEADING_DEG) * smooth((t - LOOK_END_T) / (TURN_DONE_T - LOOK_END_T)));
    }

    /** 0 -> 1 with no sudden start or stop. */
    private static double smooth(double u) {
        u = Math.max(0, Math.min(1, u));
        return u * u * (3 - 2 * u);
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


    // ======================= TOP CELL DOWN: shoot the GARDEN balls into the BOTTOM cell (from V7) =======================
    /** V5 / V7's bottom-half shooting spot. */
    public static final Pose BOTTOM_SHOT = P.of(43.55600787593538, 14.755595961245977, 180);
    /** Up the left side, well left of the HIVE frame, to just below the FLOWER (V7's path). */
    private final Pose upControl1 = P.of(20, 30, 0);
    private final Pose upControl2 = P.of(18, 125, 0);
    /** Past this y the robot is too far up the lane to turn back. */
    public static final double TURN_BACK_MAX_Y = 70;

    /** From wherever the camera saw that the top cell is down, back to the bottom shooting spot. */
    public Path toBottomShot(Pose from) {
        return Paths.curve(from, P.of(27, 28, 0), BOTTOM_SHOT).linear(from, BOTTOM_SHOT);
    }

    /** Bottom shooting spot -> just below the FLOWER (path 3's approach point). */
    public Path bottomShotToFlower() {
        return Paths.curve(BOTTOM_SHOT, upControl1, upControl2, p3Approach).linear(BOTTOM_SHOT, p3Approach);
    }

    // ======================= PARK =======================
    /**
     * Current pose -> park spot, turning to 125 deg on the way: a straight line from the top half. From the bottom half
     * it first goes sideways out from the red wall, so it can't drag along the wall FLOWER.
     */
    public Path parkFrom(Pose from) {
        if (from.y() > PARK_STRAIGHT_MIN_Y) return Paths.line(from, parkEnd).linear(from, parkEnd);
        return Paths.curve(from, P.of(27, from.y(), 0), P.of(24, 75, 0), parkEnd).linear(from, parkEnd);
    }

    private static final double PARK_STRAIGHT_MIN_Y = 70;

    /**
     * Seconds parkFrom() needs from here (a bit generous). speed: how fast the robot is going now, in/s - it may have to
     * brake and turn around first. Raise PARK_BASE_SEC if it ever parks late.
     */
    public double parkDriveSec(Pose from, double speed) {
        double distance = Math.hypot(from.x() - parkEnd.x(), from.y() - parkEnd.y());
        if (from.y() <= PARK_STRAIGHT_MIN_Y) distance = 1.2 * distance + 10;
        return PARK_BASE_SEC + distance / PARK_SPEED_IN_S + PARK_BRAKE_SEC_PER_IN_S * speed;
    }

    private static final double PARK_BASE_SEC = 0.7, PARK_SPEED_IN_S = 40, PARK_BRAKE_SEC_PER_IN_S = 0.012;
}
