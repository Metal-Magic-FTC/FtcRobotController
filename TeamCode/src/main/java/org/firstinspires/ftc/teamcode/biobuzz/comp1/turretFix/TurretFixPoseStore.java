package org.firstinspires.ftc.teamcode.biobuzz.comp1.turretFix;

import com.pedropathing.math.Pose;

/**
 * Hands the robot pose from an Auto to the turretFix TeleOp. Static fields live as long as the Robot Controller app,
 * so a pose saved during Auto is still here when the TeleOp is INIT'd (as long as the app is not restarted).
 *
 * IN THE AUTO: call  TurretFixPoseStore.save(follower.pose());  every loop (or at least as the last thing it does).
 * The Auto must zero the turret facing FRONT at its INIT (AutoV5 does), so the TeleOp can keep the encoder count.
 *
 * The TeleOp takes the pose ONCE (take()), so running the TeleOp a second time starts from the fixed start spot
 * again. A pose older than MAX_AGE_SEC is ignored (stale, e.g. from a practice run long ago).
 */
public final class TurretFixPoseStore {

    private TurretFixPoseStore() {}

    /** Ignore a saved pose older than this (Auto end -> TeleOp INIT is normally well under a minute). */
    public static final double MAX_AGE_SEC = 300;

    private static Pose saved = null;
    private static long savedAtNanos = 0;

    /** Call from the Auto, every loop. */
    public static synchronized void save(Pose pose) {
        saved = pose;
        savedAtNanos = System.nanoTime();
    }

    /** The Auto's last pose if it is fresh, else null. Clears it (one use). */
    public static synchronized Pose take() {
        Pose p = saved;
        boolean fresh = p != null && (System.nanoTime() - savedAtNanos) / 1e9 <= MAX_AGE_SEC;
        saved = null;
        return fresh ? p : null;
    }
}
