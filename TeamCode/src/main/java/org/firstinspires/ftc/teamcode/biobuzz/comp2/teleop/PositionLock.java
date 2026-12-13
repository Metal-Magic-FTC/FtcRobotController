package org.firstinspires.ftc.teamcode.biobuzz.comp2.teleop;

/**
 * DEFENSE: whenever the driver gives no drive input, the robot locks in place. If something pushes it, it pushes back
 * and returns to the same spot and heading.
 *
 * There is no force sensor, so the push is measured by what it does to the odometry: the further and faster the robot
 * is moved, the harder it drives back (a stiff spring + damper). It settles where its push equals the other robot's,
 * up to full power.
 *
 *   BRAKING  - sticks just released while moving: full reverse power right away, no coasting
 *   LOCKED   - on its spot, motors off (brake mode)
 *   PUSHING  - moved more than START_IN / START_DEG: driving back until within STOP_IN / STOP_DEG
 *   PUSHING (LIMITED) - pushed hard without moving for STUCK_SEC: STUCK_POWER until the robot moves again
 *
 * Only plain numbers in and out (no hardware), so it can be simulated. Poses: inches / radians in the field frame, + turn
 * = counter-clockwise. Output powers: robot frame, + forward, + left, + counter-clockwise (same as follower.manual()).
 */
public class PositionLock {

    // ======================= TUNE THESE =======================
    /** Moved this far off the spot = push back. Too small = it buzzes while standing still. */
    public static double START_IN = 0.5, START_DEG = 2.0;
    /** Back within this = done, motors off. Must be smaller than START_*. */
    public static double STOP_IN = 0.2, STOP_DEG = 0.8;
    /** Power per inch / per radian off the spot (0.15 = full power ~6 in off). Higher = stiffer; too high = it shakes. */
    public static double KP_DRIVE = 0.15, KP_TURN = 2.0;
    /** Power against the speed, per in/s and per rad/s. Raise if it swings past its spot, lower if it buzzes. */
    public static double KD_DRIVE = 0.020, KD_TURN = 0.12;
    /** Smallest push, so the wheels actually turn on the last bit (friction). */
    public static double MIN_DRIVE = 0.06, MIN_TURN = 0.05;
    /** Most wheel power it may use. */
    public static double MAX_POWER = 1.0;
    /** Stuck = more than STUCK_POWER for STUCK_SEC while slower than MOVING_*. Then at most STUCK_POWER. */
    public static double STUCK_POWER = 0.5, STUCK_SEC = 2.0;
    public static double MOVING_IN_S = 3.0, MOVING_DEG_S = 20.0;

    /** BRAKING: power per in/s, and the speeds below which the spot is locked. */
    private static final double BRAKE_KD = 0.025;
    private static final double STOPPED_IN_S = 5.0, STOPPED_RAD_S = 0.5;
    /** Lock wherever it is after this long, so a push right after letting go can't keep it braking forever. */
    private static final double BRAKE_MAX_SEC = 0.5;
    /** A pose change faster than this is an odometry glitch, not a push: lock the new pose instead of driving to the old. */
    private static final double GLITCH_IN_S = 150.0, GLITCH_IN = 3.0;

    private enum State { DRIVING, BRAKING, LOCKED, PUSHING }

    private State state = State.DRIVING;
    private double lockX, lockY, lockHeading;
    private double lastX, lastY, lastTime = Double.NaN;
    private double brakeStart, stuckSince = Double.NaN;
    private boolean limited = false;
    private double forward, strafe, turn, errorIn, errorDeg;

    /** The driver is driving (any stick input), or the pose was just reset: forget the spot. */
    public void release() {
        state = State.DRIVING;
        lastTime = Double.NaN;
        stuckSince = Double.NaN;
        limited = false;
        errorIn = 0;
        errorDeg = 0;
        setPowers(0, 0, 0);
    }

    /** The pose was corrected by this much without the robot moving (camera): move the spot along, so it stays put. */
    public void shift(double dx, double dy, double dHeading) {
        lockX += dx;
        lockY += dy;
        lockHeading += dHeading;
        lastX += dx;
        lastY += dy;
    }

    /** Call every loop with no drive input, then send forward() / strafe() / turn() to the drivetrain. */
    public void update(double time, double x, double y, double heading, double vx, double vy, double omega) {
        double sum = x + y + heading + vx + vy + omega;
        if (Double.isNaN(sum) || Double.isInfinite(sum)) { // bad odometry read: never drive on it
            release();
            return;
        }
        boolean glitch = !Double.isNaN(lastTime)
                && Math.hypot(x - lastX, y - lastY) > GLITCH_IN + GLITCH_IN_S * Math.max(0, time - lastTime);
        lastX = x;
        lastY = y;
        lastTime = time;

        double cos = Math.cos(heading), sin = Math.sin(heading);
        double vForward = vx * cos + vy * sin, vLeft = -vx * sin + vy * cos;
        double speed = Math.hypot(vx, vy);

        if (state == State.DRIVING) {
            state = State.BRAKING;
            brakeStart = time;
        }
        if (glitch) lockHere(x, y, heading);
        if (state == State.BRAKING) {
            boolean stopped = speed < STOPPED_IN_S && Math.abs(omega) < STOPPED_RAD_S;
            if (!stopped && time - brakeStart < BRAKE_MAX_SEC) {
                setPowers(-BRAKE_KD * vForward, -BRAKE_KD * vLeft, -KD_TURN * omega);
                limitTo(MAX_POWER);
                return;
            }
            lockHere(x, y, heading);
        }

        double ex = lockX - x, ey = lockY - y;
        double eh = Math.atan2(Math.sin(lockHeading - heading), Math.cos(lockHeading - heading));
        errorIn = Math.hypot(ex, ey);
        errorDeg = Math.toDegrees(eh);
        if (state == State.LOCKED && (errorIn > START_IN || Math.abs(errorDeg) > START_DEG)) state = State.PUSHING;
        if (state == State.PUSHING && errorIn < STOP_IN && Math.abs(errorDeg) < STOP_DEG && speed < STOPPED_IN_S
                && Math.abs(omega) < STOPPED_RAD_S) {
            state = State.LOCKED;
        }
        if (state == State.LOCKED) {
            stuckSince = Double.NaN;
            limited = false;
            setPowers(0, 0, 0);
            return;
        }

        double eForward = ex * cos + ey * sin, eLeft = -ex * sin + ey * cos;
        double f = KP_DRIVE * eForward - KD_DRIVE * vForward;
        double s = KP_DRIVE * eLeft - KD_DRIVE * vLeft;
        double t = KP_TURN * eh - KD_TURN * omega;
        if (errorIn > STOP_IN) { // friction: a little extra straight toward the spot
            f += MIN_DRIVE * eForward / errorIn;
            s += MIN_DRIVE * eLeft / errorIn;
        }
        if (Math.abs(errorDeg) > STOP_DEG) t += MIN_TURN * Math.signum(eh);
        setPowers(f, s, t);

        // Pushing hard and not moving (pinned / against a wall): ease off so the motors and battery survive
        boolean moving = speed > MOVING_IN_S || Math.abs(omega) > Math.toRadians(MOVING_DEG_S);
        if (moving) {
            stuckSince = Double.NaN;
            limited = false;
        } else if (!limited) {
            if (wheelPower() <= STUCK_POWER) stuckSince = Double.NaN;
            else if (Double.isNaN(stuckSince)) stuckSince = time;
            else if (time - stuckSince >= STUCK_SEC) limited = true;
        }
        limitTo(limited ? Math.min(STUCK_POWER, MAX_POWER) : MAX_POWER);
    }

    private void lockHere(double x, double y, double heading) {
        lockX = x;
        lockY = y;
        lockHeading = heading;
        stuckSince = Double.NaN;
        limited = false;
        state = State.LOCKED;
    }

    private void setPowers(double f, double s, double t) {
        forward = f;
        strafe = s;
        turn = t;
    }

    /** Power of the hardest-working mecanum wheel. */
    private double wheelPower() {
        return Math.abs(forward) + Math.abs(strafe) + Math.abs(turn);
    }

    /** Scales all three together, so the push keeps its direction. */
    private void limitTo(double max) {
        double wheel = wheelPower();
        if (wheel > max) setPowers(forward * max / wheel, strafe * max / wheel, turn * max / wheel);
    }

    public double forward() {
        return forward;
    }

    public double strafe() {
        return strafe;
    }

    public double turn() {
        return turn;
    }

    public String status() {
        switch (state) {
            case DRIVING:
                return "off (driving)";
            case BRAKING:
                return "BRAKING";
            case LOCKED:
                return "LOCKED";
            default:
                return String.format(java.util.Locale.US, "PUSHING BACK%s  %.1f in, %.0f° off  power %.0f%%",
                        limited ? " (STUCK, limited)" : "", errorIn, Math.abs(errorDeg), 100 * wheelPower());
        }
    }
}
