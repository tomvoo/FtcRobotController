package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

/**
 * Drop-in subclass of {@link BioBuzzMecanumRobot} that replaces the launcher motor's built-in
 * {@code RUN_USING_ENCODER} velocity loop with a 2-zone software controller:
 * <ul>
 *   <li><b>Bang-bang recovery zone</b> ({@code target - velocity > BANG_BANG_THRESHOLD}): commands
 *       full {@code 1.0} power and resets PID error history to eliminate integral windup.</li>
 *   <li><b>Hold zone</b> ({@code target - velocity <= BANG_BANG_THRESHOLD}): runs feedforward
 *       ({@code kS + kV * target}) + gentle FTCLib {@link PIDController} scaled by battery voltage
 *       compensation ({@code NOMINAL_VOLTAGE / batteryVoltage}), clipped to {@code [0.0, 1.0]}
 *       (coast-only, never reverse-driving the flywheel).</li>
 * </ul>
 *
 * <p>Readiness ({@link #isLauncherSettled()}, {@link #isLauncherAtSpeed()}, and
 * {@link #isPollenLauncherAtSpeed()}) requires the flywheel to stay continuously inside the
 * upper-and-lower speed band {@code [target - VELOCITY_TOLERANCE_BELOW, target + VELOCITY_TOLERANCE_ABOVE]}
 * for at least {@link #SETTLE_TIME_MS} (replacing the base class's one-sided
 * {@code LAUNCHER_MIN_VELOCITY} / {@code POLLEN_MIN_VELOCITY} check to prevent feeding during
 * post-recovery overshoot).
 *
 * <p>Usage:
 * <pre>{@code
 * private final BioBuzzMecanumRobot robot = new BioBuzzMecanumRobotPID();
 * }</pre>
 * Call {@link #update()} once per loop so the launcher controller updates continuously (polling
 * velocity/readiness getters also auto-ticks if more than 2 ms have elapsed since the last update).
 * Shot cadence and ball-blocker modulation live in {@link ShooterFeederCadence} (accessible via
 * {@link #updateFeeder(boolean, boolean, double)}).
 */
@Config
public class BioBuzzMecanumRobotPID extends BioBuzzMecanumRobot {

    public static double kP = 0.002;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kV = 0.00038;
    public static double kS = 0.1;
    public static double NOMINAL_VOLTAGE = 12.0;
    public static double VOLTAGE_READ_INTERVAL_MS = 100.0;
    /** Low-pass EMA time constant (ms) for voltage compensation. Set <= 0 for unfiltered reads. */
    public static double VOLTAGE_FILTER_TAU_MS = 1500.0;

    /** Velocity error (ticks/sec) above which full 1.0 bang-bang recovery engages. Set <= 0 to disable. */
    public static double BANG_BANG_THRESHOLD = 70.0;

    /** Lower and upper speed-band tolerances around the active target velocity (ticks/sec). */
    public static double VELOCITY_TOLERANCE_BELOW = 30.0;
    public static double VELOCITY_TOLERANCE_ABOVE = 45.0;

    /** Continuous dwell time (ms) required inside the speed band before reporting settled/ready. */
    public static double SETTLE_TIME_MS = 45.0;

    private static final long AUTO_TICK_STALE_NS = 2_000_000L;
    private static final double MIN_VALID_VOLTAGE = 7.0;
    private static final double MAX_VALID_VOLTAGE = 16.0;

    private final boolean manualBulkCaching;
    private final PIDController launcherPID = new PIDController(kP, kI, kD);
    private final ShooterFeederCadence feederCadence = new ShooterFeederCadence();

    private VoltageSensor batteryVoltageSensor;
    private List<LynxModule> hubs;

    private double launcherTarget = 0.0;
    private double launcherVelocity = 0.0;
    private double launcherPower = 0.0;
    private double lastSentPower = Double.NaN;
    private double batteryVoltage = NOMINAL_VOLTAGE;
    private double rawBatteryVoltage = NOMINAL_VOLTAGE;
    private long lastVoltageReadNs = 0L;
    private long lastUpdateNs = 0L;
    private long lastCacheClearNs = 0L;

    private boolean bangBangActive = false;
    private boolean inSpeedBand = false;
    private boolean launcherSettled = false;
    private long inBandSinceNs = 0L;

    /**
     * Creates a custom-PID Mecanum robot abstraction using {@link LynxModule.BulkCachingMode#AUTO},
     * which is safe for drop-in use in {@code LinearOpMode} {@code RUN_TO_POSITION} loops and Pedro
     * Pathing OpModes.
     */
    public BioBuzzMecanumRobotPID() {
        this(false);
    }

    /**
     * Creates a custom-PID Mecanum robot abstraction with selectable hub bulk caching mode.
     *
     * @param manualBulkCaching true to configure {@link LynxModule.BulkCachingMode#MANUAL} for
     *     dedicated iterative loops that call {@link #clearBulkCache()} or {@link #update()} once
     *     per loop; false to use {@link LynxModule.BulkCachingMode#AUTO}
     */
    public BioBuzzMecanumRobotPID(boolean manualBulkCaching) {
        this.manualBulkCaching = manualBulkCaching;
    }

    @Override
    protected void initLauncher(HardwareMap hardwareMap) {
        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher.setPower(0.0);

        launcher2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher2.setPower(0.0);

        batteryVoltageSensor = selectLauncherVoltageSensor(hardwareMap);
        double initialVoltage = (batteryVoltageSensor != null)
                ? batteryVoltageSensor.getVoltage()
                : NOMINAL_VOLTAGE;
        if (isValidVoltage(initialVoltage)) {
            rawBatteryVoltage = initialVoltage;
            batteryVoltage = initialVoltage;
        } else {
            rawBatteryVoltage = NOMINAL_VOLTAGE;
            batteryVoltage = NOMINAL_VOLTAGE;
        }
        lastVoltageReadNs = System.nanoTime();

        hubs = hardwareMap.getAll(LynxModule.class);
        LynxModule.BulkCachingMode mode = manualBulkCaching
                ? LynxModule.BulkCachingMode.MANUAL
                : LynxModule.BulkCachingMode.AUTO;
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(mode);
        }

        launcherTarget = 0.0;
        launcherVelocity = 0.0;
        launcherPower = 0.0;
        lastSentPower = 0.0;
        lastUpdateNs = 0L;
        lastCacheClearNs = 0L;
        bangBangActive = false;
        inSpeedBand = false;
        launcherSettled = false;
        inBandSinceNs = 0L;
        launcherPID.reset();
        feederCadence.reset();
    }

    /** Clears all hub bulk caches (used in {@code MANUAL} loops and around {@code RUN_TO_POSITION} transitions). */
    @Override
    public void clearBulkCache() {
        if (hubs == null) {
            return;
        }
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        lastCacheClearNs = System.nanoTime();
    }

    @Override
    public void update() {
        if (launcher == null) {
            return;
        }
        long now = System.nanoTime();
        if (manualBulkCaching && lastCacheClearNs <= lastUpdateNs) {
            clearBulkCache();
        }

        launcherVelocity = launcher.getVelocity();
        boolean inBangBang = launcherTarget > 0.0
                && BANG_BANG_THRESHOLD > 0.0
                && (launcherTarget - launcherVelocity) > BANG_BANG_THRESHOLD;

        if (!inBangBang && batteryVoltageSensor != null
                && (now - lastVoltageReadNs) >= VOLTAGE_READ_INTERVAL_MS * 1e6) {
            double dtMs = (now - lastVoltageReadNs) / 1e6;
            double sample = batteryVoltageSensor.getVoltage();
            lastVoltageReadNs = now;
            if (isValidVoltage(sample)) {
                rawBatteryVoltage = sample;
                if (VOLTAGE_FILTER_TAU_MS <= 0.0) {
                    batteryVoltage = sample;
                } else {
                    // Cap dt so a single read after bang-bang or a pause cannot jump the filter.
                    double maxDtMs = VOLTAGE_READ_INTERVAL_MS > 0.0 ? VOLTAGE_READ_INTERVAL_MS : 100.0;
                    double effectiveDtMs = Math.min(Math.max(dtMs, 0.0), maxDtMs);
                    double alpha = 1.0 - Math.exp(-effectiveDtMs / VOLTAGE_FILTER_TAU_MS);
                    batteryVoltage += alpha * (sample - batteryVoltage);
                }
            }
        }

        launcherPID.setPID(kP, kI, kD);

        if (launcherTarget <= 0.0) {
            launcherPower = 0.0;
            bangBangActive = false;
            inSpeedBand = false;
            launcherSettled = false;
            inBandSinceNs = 0L;
            launcherPID.reset();
        } else {
            if (inBangBang) {
                bangBangActive = true;
                launcherPower = 1.0;
                // Clear PID error history during bang-bang so exiting into the hold zone has zero windup.
                launcherPID.reset();
            } else {
                bangBangActive = false;
                double feedforward = kS + kV * launcherTarget;
                double feedback = launcherPID.calculate(launcherVelocity, launcherTarget);
                double voltageComp = NOMINAL_VOLTAGE / Math.max(batteryVoltage, MIN_VALID_VOLTAGE);
                // Coast-only [0.0, 1.0]: never reverse-drive the flywheel to slow down.
                launcherPower = Range.clip((feedforward + feedback) * voltageComp, 0.0, 1.0);
            }

            double minAllowed = launcherTarget - Math.max(0.0, VELOCITY_TOLERANCE_BELOW);
            double maxAllowed = launcherTarget + Math.max(0.0, VELOCITY_TOLERANCE_ABOVE);
            boolean wasInBand = inSpeedBand;
            inSpeedBand = launcherVelocity >= minAllowed && launcherVelocity <= maxAllowed;
            if (inSpeedBand) {
                if (!wasInBand) {
                    inBandSinceNs = now;
                }
                double dwellMs = (now - inBandSinceNs) / 1e6;
                launcherSettled = dwellMs >= Math.max(0.0, SETTLE_TIME_MS);
            } else {
                inBandSinceNs = 0L;
                launcherSettled = false;
            }
        }

        if (launcherTarget > 0.0 || lastSentPower != 0.0) {
            launcher.setPower(launcherPower);
            launcher2.setPower(launcherPower);
            lastSentPower = launcherPower;
        }
        lastUpdateNs = now;
    }

    private void ensureUpdated() {
        if (launcher != null && (System.nanoTime() - lastUpdateNs) > AUTO_TICK_STALE_NS) {
            update();
        }
    }

    /** Sets an arbitrary closed-loop target velocity (ticks/sec) for the custom PID controller. */
    public void setLauncherTargetVelocity(double targetTicksPerSec) {
        if (targetTicksPerSec <= 0.0) {
            stopLauncher();
            return;
        }
        if (Math.abs(launcherTarget - targetTicksPerSec) > 1e-3) {
            launcherPID.reset();
            bangBangActive = false;
            inSpeedBand = false;
            launcherSettled = false;
            inBandSinceNs = 0L;
        }
        launcherTarget = targetTicksPerSec;
    }

    @Override
    public void spinUpLauncher() {
        setLauncherTargetVelocity(LAUNCHER_TARGET_VELOCITY);
        if (!manualBulkCaching) {
            ensureUpdated();
        }
    }

    @Override
    public void spinUpPollenLauncher() {
        setLauncherTargetVelocity(POLLEN_TARGET_VELOCITY);
        if (!manualBulkCaching) {
            ensureUpdated();
        }
    }

    @Override
    public void stopLauncher() {
        launcherTarget = 0.0;
        launcherPower = 0.0;
        bangBangActive = false;
        inSpeedBand = false;
        launcherSettled = false;
        inBandSinceNs = 0L;
        launcherPID.reset();
        if (launcher != null) {
            launcher.setPower(0.0);
            launcher2.setPower(0.0);
        }
        lastSentPower = 0.0;
    }

    @Override
    public void stopAll() {
        feederCadence.reset();
        super.stopAll();
    }

    @Override
    public double getLauncherVelocity() {
        ensureUpdated();
        return launcherVelocity;
    }

    /**
     * True when the launcher is targeting {@link #LAUNCHER_TARGET_VELOCITY} and has settled
     * continuously inside {@code [target - VELOCITY_TOLERANCE_BELOW, target + VELOCITY_TOLERANCE_ABOVE]}
     * for at least {@link #SETTLE_TIME_MS}.
     */
    @Override
    public boolean isLauncherAtSpeed() {
        ensureUpdated();
        return isSettledAtTarget(LAUNCHER_TARGET_VELOCITY);
    }

    /**
     * True when the launcher is targeting {@link #POLLEN_TARGET_VELOCITY} and has settled
     * continuously inside {@code [target - VELOCITY_TOLERANCE_BELOW, target + VELOCITY_TOLERANCE_ABOVE]}
     * for at least {@link #SETTLE_TIME_MS}.
     */
    @Override
    public boolean isPollenLauncherAtSpeed() {
        ensureUpdated();
        return isSettledAtTarget(POLLEN_TARGET_VELOCITY);
    }

    private boolean isSettledAtTarget(double expectedTarget) {
        if (!launcherSettled || launcherTarget <= 0.0) {
            return false;
        }
        double tolBelow = Math.max(0.0, VELOCITY_TOLERANCE_BELOW);
        double tolAbove = Math.max(0.0, VELOCITY_TOLERANCE_ABOVE);
        return Math.abs(launcherTarget - expectedTarget) <= 1.0
                && launcherVelocity >= expectedTarget - tolBelow
                && launcherVelocity <= expectedTarget + tolAbove;
    }

    /** True when the measured flywheel velocity is currently inside the active target band. */
    public boolean isInSpeedBand() {
        ensureUpdated();
        return inSpeedBand;
    }

    /** True when the flywheel has stayed continuously in the active target band for {@link #SETTLE_TIME_MS}. */
    public boolean isLauncherSettled() {
        ensureUpdated();
        return launcherSettled;
    }

    /** True when full-power bang-bang recovery is currently active. */
    public boolean isBangBangActive() {
        ensureUpdated();
        return bangBangActive;
    }

    /**
     * Advances the {@link ShooterFeederCadence} state machine and applies ball blocker, windmill,
     * and intake outputs to the hardware.
     */
    public ShooterFeederCadence.State updateFeeder(
            boolean shootRequested, boolean launcherReady, double baseIntakePower) {
        ensureUpdated();
        ShooterFeederCadence.State state = feederCadence.update(
                shootRequested, launcherReady, launcherTarget, launcherVelocity);
        feederCadence.applyOutputs(this, baseIntakePower);
        return state;
    }

    public ShooterFeederCadence getFeederCadence() {
        return feederCadence;
    }

    public ShooterFeederCadence.State getFeedState() {
        return feederCadence.getState();
    }

    public double getLauncherTargetVelocity() {
        return launcherTarget;
    }

    public double getLauncherPower() {
        return launcherPower;
    }

    public double getBatteryVoltage() {
        return batteryVoltage;
    }

    public double getRawBatteryVoltage() {
        return rawBatteryVoltage;
    }

    private VoltageSensor selectLauncherVoltageSensor(HardwareMap hardwareMap) {
        String launcherConn = (launcher != null && launcher.getController() != null)
                ? launcher.getController().getConnectionInfo()
                : null;
        VoltageSensor fallback = null;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            if (fallback == null) {
                fallback = sensor;
            }
            if (launcherConn != null && launcherConn.equals(sensor.getConnectionInfo())) {
                return sensor;
            }
        }
        return fallback;
    }

    private static boolean isValidVoltage(double voltage) {
        return !Double.isNaN(voltage)
                && voltage >= MIN_VALID_VOLTAGE
                && voltage <= MAX_VALID_VOLTAGE;
    }
}
