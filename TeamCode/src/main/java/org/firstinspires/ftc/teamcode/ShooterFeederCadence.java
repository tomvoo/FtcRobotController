package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.Range;

/**
 * Reusable shot-cadence, intake-speed, and ball-blocker recovery modulator for the BioBuzz
 * flywheel shooter.
 *
 * <p>Implements a timed shooting cadence that automatically extends whenever flywheel recovery
 * takes longer than {@link #CADENCE_INTERVAL_MS}, with two blocker policies selectable live via
 * FTC Dashboard:
 * <ul>
 *   <li><b>Drop-triggered blocker (default, {@link #CLOSE_BLOCKER_ON_CADENCE} {@code = false}):</b>
 *       Once the flywheel settles for the first shot of a burst, the ball blocker stays
 *       <b>open</b> during normal cadence / light Pollen intake-speed pauses ({@link #FEED_INTAKE_POWER}
 *       &lt;-&gt; {@link #RECOVER_INTAKE_POWER}) to avoid ~230 ms servo-cycling overhead, and
 *       <b>snaps closed immediately</b> whenever velocity drops by at least
 *       {@link #BLOCKER_CLOSE_DROP_TPS} (e.g., Nectar or a double-feed), when switching targets
 *       mid-burst, before the first shot settles, or when idle.</li>
 *   <li><b>Every-pulse blocker ({@link #CLOSE_BLOCKER_ON_CADENCE} {@code = true}):</b>
 *       Closes the ball blocker on every {@link State#WAIT_READY} cadence pause and enforces
 *       {@link #MIN_CLOSED_MS} so the servo finishes closing before reopening.</li>
 * </ul>
 *
 * <p>States:
 * <ul>
 *   <li>{@link State#IDLE}: shoot not requested -&gt; blocker closed, windmill stopped, base intake
 *       power passes through unchanged.</li>
 *   <li>{@link State#WAIT_READY}: shoot requested, waiting for cadence and/or flywheel recovery
 *       -&gt; intake slowed to {@link #RECOVER_INTAKE_POWER} so Pollen stays retained without
 *       jamming, windmill stopped, and blocker either open (intake-only pause) or closed (initial
 *       spin-up, target switch, {@link #CLOSE_BLOCKER_ON_CADENCE}, or drop &gt;=
 *       {@link #BLOCKER_CLOSE_DROP_TPS}). Transitions to {@link State#FEEDING} once the flywheel
 *       is settled AND (after the first shot) {@link #CADENCE_INTERVAL_MS} has elapsed AND (if the
 *       blocker actually closed) {@link #MIN_CLOSED_MS} has elapsed.</li>
 *   <li>{@link State#FEEDING}: blocker open, windmill {@code 1.0}, intake {@link #FEED_INTAKE_POWER}.
 *       Transitions to {@link State#WAIT_READY} immediately on a big drop (&gt;=
 *       {@link #BLOCKER_CLOSE_DROP_TPS}, closing the blocker), or on {@link #FEED_OPEN_MS} elapsed
 *       (if {@code > 0}), or after {@link #MIN_OPEN_MS} on a smaller shot drop (&gt;=
 *       {@link #SHOT_DROP_THRESHOLD_TPS}).</li>
 * </ul>
 *
 * <p>All parameters are live-tunable in FTC Dashboard under {@code ShooterFeederCadence}. Set
 * {@link #FEED_OPEN_MS} {@code <= 0} to disable timed intake pulsing and stream continuously until
 * a velocity drop triggers recovery.
 */
@Config
public class ShooterFeederCadence {

    /**
     * When false (default), normal cadence / light-drop pauses only modulate intake speed while
     * keeping the ball blocker open, and the blocker snaps shut only on large velocity drops
     * (&gt;= {@link #BLOCKER_CLOSE_DROP_TPS}), target switches, initial spin-up, or idle.
     * Set true to close the ball blocker on every cadence pause.
     */
    public static boolean CLOSE_BLOCKER_ON_CADENCE = false;

    /** Velocity drop (tps below target) that immediately snaps the ball blocker shut for recovery. */
    public static double BLOCKER_CLOSE_DROP_TPS = 80.0;

    public static double CADENCE_INTERVAL_MS = 320.0;
    public static double FEED_OPEN_MS = 200.0;
    public static double MIN_OPEN_MS = 80.0;
    /** Minimum time (ms) the blocker stays closed whenever it actually closes so the servo finishes swinging. */
    public static double MIN_CLOSED_MS = 150.0;
    /** Smaller velocity drop (tps below target) that ends a FEEDING pulse early (modulates intake speed). */
    public static double SHOT_DROP_THRESHOLD_TPS = 45.0;
    public static double FEED_INTAKE_POWER = 1.0;
    /** Reduced forward intake power during WAIT_READY pauses so Pollen stays retained in the intake. */
    public static double RECOVER_INTAKE_POWER = 0.4;

    public enum State {
        IDLE,
        WAIT_READY,
        FEEDING
    }

    private State state = State.IDLE;
    private boolean blockerClosed = true;
    private long lastFeedStartNs = 0L;
    private long lastCloseNs = 0L;
    private boolean hasShotInBurst = false;
    private int burstShotCount = 0;
    private double lastTargetVelocity = Double.NaN;

    /** Resets the state machine back to {@link State#IDLE}. */
    public void reset() {
        state = State.IDLE;
        blockerClosed = true;
        lastFeedStartNs = 0L;
        lastCloseNs = 0L;
        hasShotInBurst = false;
        burstShotCount = 0;
        lastTargetVelocity = Double.NaN;
    }

    /**
     * Advances the feeder state machine using {@link System#nanoTime()}.
     *
     * @param shootRequested true while the driver or autonomous routine wants to shoot
     * @param launcherReady true when the flywheel is settled inside its target velocity band
     * @param targetVelocity active launcher target velocity (ticks/sec)
     * @param currentVelocity measured launcher velocity (ticks/sec)
     * @return the updated feeder state for this loop
     */
    public State update(boolean shootRequested, boolean launcherReady,
                        double targetVelocity, double currentVelocity) {
        return update(shootRequested, launcherReady, targetVelocity, currentVelocity,
                System.nanoTime());
    }

    /**
     * Advances the feeder state machine at an explicit monotonic timestamp (nanoseconds).
     */
    public State update(boolean shootRequested, boolean launcherReady,
                        double targetVelocity, double currentVelocity, long nowNs) {
        if (!shootRequested) {
            reset();
            return state;
        }

        boolean targetChanged = !Double.isNaN(lastTargetVelocity)
                && Math.abs(targetVelocity - lastTargetVelocity) > 1.0;
        lastTargetVelocity = targetVelocity;

        if (state == State.IDLE) {
            state = State.WAIT_READY;
            blockerClosed = true;
            hasShotInBurst = false;
            burstShotCount = 0;
        } else if (targetChanged) {
            // Close immediately when switching shooter setpoints mid-burst until the new speed settles.
            if (!blockerClosed) {
                lastCloseNs = nowNs;
            }
            blockerClosed = true;
            state = State.WAIT_READY;
        }

        double velocityDrop = targetVelocity - currentVelocity;
        boolean bigDropDetected = BLOCKER_CLOSE_DROP_TPS > 0.0
                && velocityDrop >= BLOCKER_CLOSE_DROP_TPS;

        if (state == State.WAIT_READY) {
            if (!hasShotInBurst) {
                blockerClosed = true;
            } else if (!blockerClosed && bigDropDetected) {
                // Catch a large drop (e.g., Nectar hitting the flywheel right after a timed pulse ended).
                blockerClosed = true;
                lastCloseNs = nowNs;
            }

            double sinceLastFeedMs = (nowNs - lastFeedStartNs) / 1e6;
            double sinceCloseMs = (nowNs - lastCloseNs) / 1e6;
            boolean cadenceElapsed = !hasShotInBurst
                    || sinceLastFeedMs >= Math.max(0.0, CADENCE_INTERVAL_MS);
            boolean closeTimeElapsed = !hasShotInBurst
                    || !blockerClosed
                    || sinceCloseMs >= Math.max(0.0, MIN_CLOSED_MS);

            if (cadenceElapsed && closeTimeElapsed && launcherReady) {
                state = State.FEEDING;
                blockerClosed = false;
                lastFeedStartNs = nowNs;
                hasShotInBurst = true;
                burstShotCount++;
            }
        } else if (state == State.FEEDING) {
            double openMs = (nowNs - lastFeedStartNs) / 1e6;
            boolean timedOut = FEED_OPEN_MS > 0.0 && openMs >= FEED_OPEN_MS;
            boolean shotDropDetected = openMs >= Math.max(0.0, MIN_OPEN_MS)
                    && SHOT_DROP_THRESHOLD_TPS > 0.0
                    && velocityDrop >= SHOT_DROP_THRESHOLD_TPS;

            if (bigDropDetected) {
                state = State.WAIT_READY;
                blockerClosed = true;
                lastCloseNs = nowNs;
            } else if (timedOut || shotDropDetected) {
                state = State.WAIT_READY;
                if (CLOSE_BLOCKER_ON_CADENCE) {
                    blockerClosed = true;
                    lastCloseNs = nowNs;
                }
            }
        }

        return state;
    }

    public State getState() {
        return state;
    }

    public boolean shouldOpenBlocker() {
        return state != State.IDLE && !blockerClosed;
    }

    public double getWindmillPower() {
        return state == State.FEEDING ? 1.0 : 0.0;
    }

    public int getBurstShotCount() {
        return burstShotCount;
    }

    /**
     * Returns the intake power to command this loop without mutating the caller's sticky base
     * intake state.
     */
    public double getIntakePower(double baseIntakePower) {
        switch (state) {
            case FEEDING:
                return Range.clip(FEED_INTAKE_POWER, -1.0, 1.0);
            case WAIT_READY:
                return Range.clip(RECOVER_INTAKE_POWER, -1.0, 1.0);
            case IDLE:
            default:
                return Range.clip(baseIntakePower, -1.0, 1.0);
        }
    }

    /**
     * Applies the current blocker, windmill, and intake commands to {@code robot}.
     */
    public void applyOutputs(BioBuzzMecanumRobot robot, double baseIntakePower) {
        if (shouldOpenBlocker()) {
            robot.openBallBlocker();
        } else {
            robot.closeBallBlocker();
        }
        robot.setWindmillPower(getWindmillPower());
        robot.setIntakePower(getIntakePower(baseIntakePower));
    }
}
