package org.firstinspires.ftc.teamcode.biobuzz.comp2.teleop;

/**
 * SMART TRIGGER: holding the shoot trigger only starts feeding once the launcher is at speed AND the turret is on target.
 * If that takes longer than MAX_WAIT_SEC it feeds anyway, so a bad sensor can never stop you from shooting. Once feeding
 * it keeps going until the trigger is released (the wheel dips a bit on every ball, that must not stop the burst).
 *
 * Also says when to rumble the driver: once, when the robot BECOMES ready to shoot.
 */
public class ShotGate {

    // ======================= TUNE THESE =======================
    /** Longest the trigger can be held before it shoots no matter what. */
    public static double MAX_WAIT_SEC = 0.5;
    /** Launcher within this fraction of its target speed = ready. */
    public static double SPEED_TOLERANCE = 0.03;
    /** Turret within this of its target = ready (it rests up to 2 deg off, see TELEOP_TURRET_REST_EXIT_DEG). */
    public static double TURRET_TOLERANCE_DEG = 2.5;

    /** Rumble: ready for this long, after not being ready for that long, and not more often than every RUMBLE_GAP_SEC. */
    private static final double READY_SEC = 0.15, NOT_READY_SEC = 0.4, RUMBLE_GAP_SEC = 1.5;

    private boolean held = false, feeding = false, forced = false, ready = false;
    private boolean rumbleArmed = true;
    private double pressedAt, changedAt = Double.NaN, lastRumble = Double.NEGATIVE_INFINITY;

    /** Every loop. Returns true while the transfer should feed balls into the launcher. */
    public boolean update(double time, boolean trigger, boolean readyNow) {
        if (readyNow != ready || Double.isNaN(changedAt)) {
            ready = readyNow;
            changedAt = time;
        }
        if (!ready && time - changedAt >= NOT_READY_SEC) rumbleArmed = true;

        if (trigger && !held) pressedAt = time;
        held = trigger;
        if (!trigger) {
            feeding = false;
            forced = false;
        } else if (!feeding) {
            forced = !ready && time - pressedAt >= MAX_WAIT_SEC;
            feeding = ready || forced;
        }
        return feeding;
    }

    /** True for one loop when the robot has just become ready (call once per loop, after update()). */
    public boolean shouldRumble(double time) {
        if (!rumbleArmed || !ready || held || time - changedAt < READY_SEC || time - lastRumble < RUMBLE_GAP_SEC) {
            return false;
        }
        rumbleArmed = false;
        lastRumble = time;
        return true;
    }

    public String status() {
        if (feeding) return forced ? "SHOOTING (waited too long, was not ready)" : "SHOOTING";
        if (held) return "WAITING to be ready...";
        return ready ? "READY" : "not ready";
    }
}
