package org.firstinspires.ftc.teamcode.biobuzz.comp2.teleop;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.biobuzz.comp2.auto.PathsV9;

import java.util.ArrayList;
import java.util.List;

/**
 * DRIVE TO SHOOTING SPOT: plans a path from wherever the robot is to the shooting spot on its half of the field. The
 * whole robot (turning on the way) is checked against the walls, the HIVE frame and the FLOWERs. If the straight line is
 * blocked it tries curves around; if those are blocked too there is no path and the driver has to drive clear first.
 *
 * It can NOT see other robots: the driver has to let go if something is in the way.
 */
public final class SpotDriver {

    private SpotDriver() {}

    // ======================= SHOOTING SPOTS (change these to your favorites) =======================
    // RED field frame, {x, y, heading}. Blue uses the same numbers (the whole field is rotated for blue).
    /** Bottom half: V5 / V7's shooting spot. */
    public static final Pose BOTTOM_SPOT = PathsV9.BOTTOM_SHOT;
    /** Top half: V6 / V9's shooting spot 2. */
    public static final Pose TOP_SPOT = PoseFactory.degrees().of(63, 128, 90);

    // ======================= ROBOT AND FIELD, inches =======================
    private static final double HALF_LENGTH = 16.5 / 2, HALF_WIDTH = 16.0 / 2;
    /** Space to keep from the HIVE frame (the robot cuts corners a little) and from the FLOWERs (the top spot is 2 in off). */
    private static final double FRAME_MARGIN = 4.0, FLOWER_MARGIN = 1.5;
    private static final double FIELD = 144;
    /** {min x, min y, max x, max y}, the HIVE frame first. FLOWER sizes are estimates from the auto paths: MEASURE. */
    private static final double[][] OBSTACLES = {
            {47, 52, 97, 92},                                   // both HIVEs' frame
            {0, 41.5, 7.2, 51.5}, {136.8, 92.5, 144, 102.5},    // alliance wall FLOWERs
            {41, 137, 53, 144}, {91, 0, 103, 7},                // far wall / audience wall FLOWERs
    };
    /** Already close to something at the start (intaking at a FLOWER): it has this far to get its margin back... */
    private static final double CLEAR_WITHIN_IN = 10;
    /** ...without getting closer than this, unless it was already touching. */
    private static final double TOUCH_MARGIN = 0.75;
    private static final int SAMPLES = 40;

    private static final double[] CURVE_X = {20, 35, 50, 65, 80, 95, 110, 125};
    private static final double[] CURVE_Y_BOTTOM = {18, 26, 34}, CURVE_Y_TOP = {126, 118, 110};
    /** Finish turning at the end of the path, or (if that would clip something) this far along it. */
    private static final double[] TURN_DONE = {1.0, 0.7, 0.4};

    public static Pose spot(boolean topHalf) {
        return topHalf ? TOP_SPOT : BOTTOM_SPOT;
    }

    /** Shortest clear path to the spot, or null if there is none. */
    public static Path plan(Pose from, boolean topHalf) {
        Pose to = spot(topHalf);
        for (double done : TURN_DONE) {
            Path straight = Paths.line(from, to).linear(from, to, done);
            if (isClear(straight)) return straight;
        }

        List<double[]> controls = new ArrayList<>(); // {x, y, rough length}
        for (double x : CURVE_X) {
            for (double y : topHalf ? CURVE_Y_TOP : CURVE_Y_BOTTOM) {
                controls.add(new double[]{x, y, Math.hypot(from.x() - x, from.y() - y) + Math.hypot(to.x() - x, to.y() - y)});
            }
        }
        controls.sort((a, b) -> Double.compare(a[2], b[2]));
        for (double[] c : controls) {
            for (double done : TURN_DONE) {
                Path curve = Paths.curve(from, new Pose(c[0], c[1], 0), to).linear(from, to, done);
                if (isClear(curve)) return curve;
            }
        }
        return null;
    }

    static boolean isClear(Path path) {
        boolean[] leaving = new boolean[OBSTACLES.length + 1];  // inside its margin since the start
        boolean[] touching = new boolean[OBSTACLES.length + 1]; // touching it at the start
        double travelled = 0;
        Pose last = null;
        for (int i = 0; i <= SAMPLES; i++) {
            Pose p = path.get(i / (double) SAMPLES);
            if (last != null) travelled += Math.hypot(p.x() - last.x(), p.y() - last.y());
            last = p;
            for (int o = 0; o <= OBSTACLES.length; o++) {
                boolean hit = o < OBSTACLES.length ? hits(p, OBSTACLES[o], o == 0 ? FRAME_MARGIN : FLOWER_MARGIN) : outside(p);
                boolean touch = hit && (o == OBSTACLES.length || hits(p, OBSTACLES[o], TOUCH_MARGIN));
                if (i == 0) {
                    leaving[o] = hit;
                    touching[o] = touch;
                } else if (!hit) {
                    leaving[o] = false;
                } else if (!leaving[o] || travelled > CLEAR_WITHIN_IN || (touch && !touching[o])) {
                    return false;
                }
            }
        }
        return true;
    }

    /** Robot rectangle (turned by its heading) overlaps the box grown by the margin: separating axis test. */
    private static boolean hits(Pose p, double[] box, double margin) {
        double cos = Math.cos(p.heading()), sin = Math.sin(p.heading());
        double halfX = (box[2] - box[0]) / 2 + margin, halfY = (box[3] - box[1]) / 2 + margin;
        double dx = (box[0] + box[2]) / 2 - p.x(), dy = (box[1] + box[3]) / 2 - p.y();
        double c = Math.abs(cos), s = Math.abs(sin);
        return Math.abs(dx) <= halfX + HALF_LENGTH * c + HALF_WIDTH * s
                && Math.abs(dy) <= halfY + HALF_LENGTH * s + HALF_WIDTH * c
                && Math.abs(dx * cos + dy * sin) <= HALF_LENGTH + halfX * c + halfY * s
                && Math.abs(-dx * sin + dy * cos) <= HALF_WIDTH + halfX * s + halfY * c;
    }

    /** Any part of the robot past a wall (no margin: the robot often stands against one). */
    private static boolean outside(Pose p) {
        double c = Math.abs(Math.cos(p.heading())), s = Math.abs(Math.sin(p.heading()));
        double x = HALF_LENGTH * c + HALF_WIDTH * s, y = HALF_LENGTH * s + HALF_WIDTH * c;
        return p.x() - x < 0 || p.y() - y < 0 || p.x() + x > FIELD || p.y() + y > FIELD;
    }
}
