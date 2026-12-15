package org.firstinspires.ftc.teamcode.biobuzz.comp1.teleOp;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.biobuzz.comp1.turret.TurretConstants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * GOAL FINDER: works out where the turret must aim, from the robot's own point of view.
 * Each "sighting" = the turret pointed EXACTLY at the goal by hand from some spot: a line on the field from the turret
 * pivot through the goal. 2+ sightings from different spots cross at the goal; with more it takes the best fit.
 * Because it uses the same odometry and turret angle as the aiming, it also soaks up small pose / turret errors.
 * Top and bottom halves are kept separate. Lost when the OpMode stops: copy the PASTE numbers into the code.
 */
public class GoalFinder {

    /** Sightings must differ by at least this much in direction, or the lines barely cross (bad fix). */
    public static final double MIN_SPREAD_DEG = 15.0;

    private static class Sighting {
        final double x, y, angleRad;

        Sighting(double x, double y, double angleRad) {
            this.x = x;
            this.y = y;
            this.angleRad = angleRad;
        }
    }

    private final List<Sighting> top = new ArrayList<>(), bottom = new ArrayList<>();
    private final double[] fixTop = {Double.NaN, Double.NaN}, fixBottom = {Double.NaN, Double.NaN};
    private final double[] errTop = {Double.NaN}, errBottom = {Double.NaN};

    /** Save: the turret (at turretDeg, robot-relative, + = left) points straight at the goal from this pose. */
    public void addSighting(boolean isTop, Pose pose, double turretDeg) {
        if (Double.isNaN(turretDeg)) return;
        double h = pose.heading();
        double tx = pose.x() + TurretConstants.TURRET_FORWARD_IN * Math.cos(h) - TurretConstants.TURRET_LEFT_IN * Math.sin(h);
        double ty = pose.y() + TurretConstants.TURRET_FORWARD_IN * Math.sin(h) + TurretConstants.TURRET_LEFT_IN * Math.cos(h);
        list(isTop).add(new Sighting(tx, ty, h + Math.toRadians(turretDeg)));
        solve(isTop);
        if (has(isTop)) {
            RobotLog.ii("GOAL FINDER", String.format(Locale.US, "%s: x %.2f y %.2f (%d sightings, fit %.1f in)",
                    isTop ? "TOP" : "BOTTOM", x(isTop), y(isTop), list(isTop).size(), err(isTop)[0]));
        }
    }

    public void clear(boolean isTop) {
        list(isTop).clear();
        fix(isTop)[0] = fix(isTop)[1] = err(isTop)[0] = Double.NaN;
    }

    public boolean has(boolean isTop) {
        return !Double.isNaN(fix(isTop)[0]);
    }

    public double x(boolean isTop) {
        return fix(isTop)[0];
    }

    public double y(boolean isTop) {
        return fix(isTop)[1];
    }

    public String status(boolean isTop, double codeX, double codeY) {
        int n = list(isTop).size();
        if (n == 0) return String.format(Locale.US, "using code point (%.2f, %.2f)", codeX, codeY);
        if (!has(isTop)) {
            return n + " saved - need another from a spot at a clearly different angle to the goal";
        }
        return String.format(Locale.US, "AIMING AT (%.2f, %.2f) from %d sightings, fit ±%.1f in   PASTE: X = %.2f, %s_Y = %.2f"
                        + "  (code: %.2f, %.2f)", x(isTop), y(isTop), n, err(isTop)[0], x(isTop), isTop ? "TOP" : "BOTTOM",
                y(isTop), codeX, codeY);
    }

    // ---- least squares: the point closest to all the lines ----
    private void solve(boolean isTop) {
        List<Sighting> l = list(isTop);
        double[] f = fix(isTop);
        f[0] = f[1] = err(isTop)[0] = Double.NaN;
        if (l.size() < 2) return;
        double minA = Double.MAX_VALUE, maxA = -Double.MAX_VALUE;
        double a11 = 0, a12 = 0, a22 = 0, b1 = 0, b2 = 0;
        for (Sighting s : l) {
            // keep directions comparable to the first one (no ±180 wrap trouble)
            double a = l.get(0).angleRad + TurretConstants.wrap180(Math.toDegrees(s.angleRad - l.get(0).angleRad)) * Math.PI / 180;
            minA = Math.min(minA, a);
            maxA = Math.max(maxA, a);
            double nx = -Math.sin(s.angleRad), ny = Math.cos(s.angleRad); // normal to the line
            a11 += nx * nx;
            a12 += nx * ny;
            a22 += ny * ny;
            double d = nx * s.x + ny * s.y;
            b1 += nx * d;
            b2 += ny * d;
        }
        if (Math.toDegrees(maxA - minA) < MIN_SPREAD_DEG) return;
        double det = a11 * a22 - a12 * a12;
        if (Math.abs(det) < 1e-6) return;
        double px = (a22 * b1 - a12 * b2) / det, py = (a11 * b2 - a12 * b1) / det;
        // ignore a "crossing" behind the robot (a mis-press): the goal must be IN FRONT of every turret line
        double worst = 0;
        for (Sighting s : l) {
            double along = (px - s.x) * Math.cos(s.angleRad) + (py - s.y) * Math.sin(s.angleRad);
            if (along < 6) return;
            worst = Math.max(worst, Math.abs(-(px - s.x) * Math.sin(s.angleRad) + (py - s.y) * Math.cos(s.angleRad)));
        }
        f[0] = px;
        f[1] = py;
        err(isTop)[0] = worst;
    }

    private List<Sighting> list(boolean isTop) {
        return isTop ? top : bottom;
    }

    private double[] fix(boolean isTop) {
        return isTop ? fixTop : fixBottom;
    }

    private double[] err(boolean isTop) {
        return isTop ? errTop : errBottom;
    }
}
