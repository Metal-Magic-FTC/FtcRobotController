package org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix;

/**
 * Field + camera numbers for the turretFix OpModes. The ONLY thing taken from the old vision code is where the camera
 * sits on the robot. The AprilTag positions are computed from the competition manual (see the tables below) and can
 * be replaced row by row with tape measurements (NaN = not known).
 *
 * FIELD FRAME (Pedro, inches): origin = red wall / audience wall corner (on the tiles), +X away from the red wall,
 * +Y away from the audience, Z = height above the tiles. Heading 0 = facing +X, counter-clockwise positive.
 *
 * RED HIVE tags: 30-33 = RED WALL cell, 34-37 = AUDIENCE cell.
 *
 * HOW TO MEASURE: tape measure from the red wall (X), the audience wall (Y) and the tiles (Z) to the CENTER of each
 * tag. The HIVE tilts, so measure twice if you can: once resting RED WALL cell UP, once AUDIENCE cell UP. If only one
 * table is filled in, that one is always used.
 */
public final class TurretFixField {

    private TurretFixField() {}

    private static final double N = Double.NaN;

    // ======================= TAG CENTERS {id, x, y, z} =======================
    /*
     * COMPUTED FROM THE COMPETITION MANUAL, Section 9 (TU06/TU11) - cross-check against the real field:
     *   pivot height 43.95 (9.6.1, Fig 9-8); HIVE center-to-center 25.5 (Fig 9-10) -> red HIVE line X = 72 - 12.75
     *   = 59.25; pivot axis on the field center line Y = 72; HIVE 42.91 long, cells 12.04 deep (Fig 9-9);
     *   rests at 30 deg (Fig 9-10).
     *   Tag line along the arm: front of cell -> reference holes 9.938, holes -> cluster centerline 2.75 (Fig 9-15),
     *   so 42.91/2 - (9.938 - 2.75) = 14.27 in from the pivot.
     *   Cell floor below the pivot, b: up-cell opening bottom 53.5 / top 65.6 above the tiles at 30 deg (Fig 9-10),
     *   opening 14 tall (Fig 9-11): 43.95 + 21.455 sin30 - b cos30 = 53.5 -> b = 1.36; same with (14 - b) = 65.6 -> b = 1.39.
     *   Used b = 1.374.
     *   Tags +/-2.75 and +/-6.5 from the cluster center (Fig 9-15). Sticker faces the tiles with its red edge toward
     *   the field center (9.9), which puts them left -> right seen from the audience: 33 32 31 30 and 34 35 36 37.
     *   tilt t (+30 = RED WALL cell up):  y = 72 + s*14.27*cos t + 1.374*sin t,  z = 43.95 + s*14.27*sin t - 1.374*cos t
     *   (s = +1 for 30-33, -1 for 34-37). Replace any row with a tape measurement if the real field differs.
     */
    /** HIVE resting with the RED WALL cell UP (tilt +30). */
    public static final double[][] TAGS_RED_WALL_UP = {
            {30, 65.75, 85.04, 49.89}, {31, 62.00, 85.04, 49.89}, {32, 56.50, 85.04, 49.89}, {33, 52.75, 85.04, 49.89},
            {34, 52.75, 60.33, 35.63}, {35, 56.50, 60.33, 35.63}, {36, 62.00, 60.33, 35.63}, {37, 65.75, 60.33, 35.63},
    };
    /** HIVE resting with the AUDIENCE cell UP (tilt -30). */
    public static final double[][] TAGS_AUDIENCE_UP = {
            {30, 65.75, 83.67, 35.63}, {31, 62.00, 83.67, 35.63}, {32, 56.50, 83.67, 35.63}, {33, 52.75, 83.67, 35.63},
            {34, 52.75, 58.96, 49.89}, {35, 56.50, 58.96, 49.89}, {36, 62.00, 58.96, 49.89}, {37, 65.75, 58.96, 49.89},
    };

    // ======================= TURRET AIM POINTS =======================
    /**
     * Aim point per cell (field x, y) for code that asks TurretFixField. NaN = use the middle of that cell's tags.
     * (TurretFixOdoAim does NOT use these: it has its own estimated targets.)
     */
    public static final double RED_WALL_AIM_X = N, RED_WALL_AIM_Y = N;
    public static final double AUDIENCE_AIM_X = N, AUDIENCE_AIM_Y = N;
    /** Field half line: robot Y above it = red wall side, below = audience side (the field is 144 in deep). */
    public static final double HALF_LINE_Y = 72.0;

    // ======================= CAMERA PLACEMENT ON THE ROBOT (from the old vision code) =======================
    /** Lens position from the robot's center (forward, left) and height above the tiles, inches. */
    public static final double CAM_FORWARD = 3.53, CAM_LEFT = 0.0, CAM_HEIGHT = 8.66;
    /** Pitch + = tilted up; yaw + = turned toward robot left; roll + = camera's right side lower. */
    public static final double CAM_PITCH_DEG = 30.0, CAM_YAW_DEG = 0.0, CAM_ROLL_DEG = 0.0;
    public static final int APRILTAG_PIPELINE = 1;

    // ======================= TAGS =======================
    /** +1 = RED WALL cell (30-33), -1 = AUDIENCE cell (34-37), 0 = not a red HIVE tag. */
    public static int cellSign(int id) {
        if (id >= 30 && id <= 33) return 1;
        if (id >= 34 && id <= 37) return -1;
        return 0;
    }

    public static String cellName(int id) {
        int s = cellSign(id);
        return s > 0 ? "RED WALL" : s < 0 ? "AUDIENCE" : "other";
    }

    /** Measured {x, y, z} of a tag in a table, or null if that tag isn't measured there. */
    public static double[] tag(double[][] table, int id) {
        for (double[] row : table) {
            if ((int) row[0] == id && !Double.isNaN(row[1]) && !Double.isNaN(row[2])) {
                return new double[]{row[1], row[2], row[3]};
            }
        }
        return null;
    }

    public static boolean anyMeasured(double[][] table) {
        for (double[] row : table) if (!Double.isNaN(row[1]) && !Double.isNaN(row[2])) return true;
        return false;
    }

    /**
     * Which table matches what the camera sees: the one whose measured tag HEIGHTS are closest to the heights seen.
     * (The two resting positions differ by many inches in height, so this is clear-cut.) Null if neither is measured.
     *
     * @param ids          tag IDs seen          @param seenHeights their heights above the tiles from the camera
     */
    public static double[][] pickTable(int[] ids, double[] seenHeights) {
        boolean a = anyMeasured(TAGS_RED_WALL_UP), b = anyMeasured(TAGS_AUDIENCE_UP);
        if (a && !b) return TAGS_RED_WALL_UP;
        if (b && !a) return TAGS_AUDIENCE_UP;
        if (!a) return null;
        double errA = heightError(TAGS_RED_WALL_UP, ids, seenHeights), errB = heightError(TAGS_AUDIENCE_UP, ids, seenHeights);
        return errA <= errB ? TAGS_RED_WALL_UP : TAGS_AUDIENCE_UP;
    }

    public static String tableName(double[][] t) {
        return t == TAGS_RED_WALL_UP ? "RED WALL cell up" : t == TAGS_AUDIENCE_UP ? "AUDIENCE cell up" : "none";
    }

    /** Mean |seen height - measured height| over the tags both have (infinite if none overlap). */
    public static double heightError(double[][] table, int[] ids, double[] seenHeights) {
        double sum = 0;
        int n = 0;
        for (int i = 0; i < ids.length; i++) {
            double[] t = tag(table, ids[i]);
            if (t == null || Double.isNaN(t[2])) continue;
            sum += Math.abs(seenHeights[i] - t[2]);
            n++;
        }
        return n == 0 ? Double.POSITIVE_INFINITY : sum / n;
    }

    /** Turret aim point {x, y} for a cell (+1 red wall, -1 audience), or null if nothing is measured for it. */
    public static double[] aimPoint(int cell) {
        double ax = cell > 0 ? RED_WALL_AIM_X : AUDIENCE_AIM_X, ay = cell > 0 ? RED_WALL_AIM_Y : AUDIENCE_AIM_Y;
        if (!Double.isNaN(ax) && !Double.isNaN(ay)) return new double[]{ax, ay};
        double sx = 0, sy = 0;
        int n = 0;
        for (double[][] table : new double[][][]{TAGS_RED_WALL_UP, TAGS_AUDIENCE_UP}) {
            for (double[] row : table) {
                if (cellSign((int) row[0]) != cell || Double.isNaN(row[1]) || Double.isNaN(row[2])) continue;
                sx += row[1];
                sy += row[2];
                n++;
            }
        }
        return n == 0 ? null : new double[]{sx / n, sy / n};
    }

    // ======================= CAMERA -> ROBOT =======================
    /**
     * Limelight camera-space point (+x right, +y down, +z out of the lens, inches) -> robot frame
     * {forward, left, height above tiles}: undo roll, then pitch, then yaw, then add the lens position.
     */
    public static double[] cameraToRobot(double cx, double cy, double cz) {
        double f = cz, l = -cx, u = -cy; // camera axes as forward / left / up
        double roll = Math.toRadians(CAM_ROLL_DEG), pitch = Math.toRadians(CAM_PITCH_DEG), yaw = Math.toRadians(CAM_YAW_DEG);
        double l1 = l * Math.cos(roll) - u * Math.sin(roll);
        double u1 = l * Math.sin(roll) + u * Math.cos(roll);
        double f2 = f * Math.cos(pitch) - u1 * Math.sin(pitch); // camera tilted UP: its forward ray rises
        double u2 = f * Math.sin(pitch) + u1 * Math.cos(pitch);
        double f3 = f2 * Math.cos(yaw) - l1 * Math.sin(yaw);
        double l3 = f2 * Math.sin(yaw) + l1 * Math.cos(yaw);
        return new double[]{CAM_FORWARD + f3, CAM_LEFT + l3, CAM_HEIGHT + u2};
    }

    // ======================= POSE FROM TAGS =======================
    /**
     * Robot pose {x, y, headingRad, rmsResidualIn} from 2+ tags: the rotation + shift that best carries the tags'
     * robot-frame positions (forward, left) onto their field positions (weighted least squares, closer tags count
     * more). Returns null with fewer than 2 tags or tags too close together to give a heading.
     */
    public static double[] solvePose(double[][] robotFL, double[][] fieldXY, double[] weight) {
        int n = robotFL.length;
        if (n < 2) return null;
        double sw = 0, rf = 0, rl = 0, fx = 0, fy = 0;
        for (int i = 0; i < n; i++) {
            sw += weight[i];
            rf += weight[i] * robotFL[i][0];
            rl += weight[i] * robotFL[i][1];
            fx += weight[i] * fieldXY[i][0];
            fy += weight[i] * fieldXY[i][1];
        }
        rf /= sw; rl /= sw; fx /= sw; fy /= sw;
        double cross = 0, dot = 0, spread = 0;
        for (int i = 0; i < n; i++) {
            double a0 = robotFL[i][0] - rf, a1 = robotFL[i][1] - rl;
            double b0 = fieldXY[i][0] - fx, b1 = fieldXY[i][1] - fy;
            cross += weight[i] * (a0 * b1 - a1 * b0);
            dot += weight[i] * (a0 * b0 + a1 * b1);
            spread = Math.max(spread, Math.hypot(b0, b1));
        }
        if (spread < 1.5) return null; // tags nearly on top of each other: no reliable heading
        double h = Math.atan2(cross, dot);
        double c = Math.cos(h), s = Math.sin(h);
        double x = fx - (c * rf - s * rl), y = fy - (s * rf + c * rl);
        double err = 0;
        for (int i = 0; i < n; i++) {
            double px = x + c * robotFL[i][0] - s * robotFL[i][1];
            double py = y + s * robotFL[i][0] + c * robotFL[i][1];
            err += weight[i] * ((px - fieldXY[i][0]) * (px - fieldXY[i][0]) + (py - fieldXY[i][1]) * (py - fieldXY[i][1]));
        }
        return new double[]{x, y, h, Math.sqrt(err / sw)};
    }

    /** Where a tag is on the field, as seen by the camera from a KNOWN robot pose (to cross-check measurements). */
    public static double[] tagFromKnownPose(double rx, double ry, double rh, double forward, double left, double height) {
        double c = Math.cos(rh), s = Math.sin(rh);
        return new double[]{rx + c * forward - s * left, ry + s * forward + c * left, height};
    }
}
