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
 * {@code RUN_USING_ENCODER} velocity loop with a custom FTCLib {@link PIDController} +
 * feedforward ({@code kS + kV * target}) + battery voltage compensation loop matching
 * {@link BioBuzzStarterbotTeleopPID}.
 *
 * <p>Usage:
 * <pre>{@code
 * private final BioBuzzMecanumRobot robot = new BioBuzzMecanumRobotPID();
 * }</pre>
 * Call {@link #update()} once per loop so the launcher PID updates continuously (polling
 * {@link #getLauncherVelocity()} or {@link #isLauncherAtSpeed()} also auto-ticks if more than
 * 2 ms have elapsed since the last update).
 */
@Config
public class BioBuzzMecanumRobotPID extends BioBuzzMecanumRobot {

    public static double kP = 0.006;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kV = 0.00038;
    public static double kS = 0.05;
    public static double NOMINAL_VOLTAGE = 12.0;
    public static double VOLTAGE_READ_INTERVAL_MS = 500.0;

    private static final long AUTO_TICK_STALE_NS = 2_000_000L;

    private final boolean manualBulkCaching;
    private final PIDController launcherPID = new PIDController(kP, kI, kD);

    private VoltageSensor batteryVoltageSensor;
    private List<LynxModule> hubs;

    private double launcherTarget = 0.0;
    private double launcherVelocity = 0.0;
    private double launcherPower = 0.0;
    private double lastSentPower = Double.NaN;
    private double batteryVoltage = NOMINAL_VOLTAGE;
    private long lastVoltageReadNs = 0L;
    private long lastUpdateNs = 0L;
    private long lastCacheClearNs = 0L;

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

        if (hardwareMap.voltageSensor.iterator().hasNext()) {
            batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();
            batteryVoltage = batteryVoltageSensor.getVoltage();
        } else {
            batteryVoltageSensor = null;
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
        launcherPID.reset();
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

        if (batteryVoltageSensor != null && (now - lastVoltageReadNs) > VOLTAGE_READ_INTERVAL_MS * 1e6) {
            batteryVoltage = batteryVoltageSensor.getVoltage();
            lastVoltageReadNs = now;
        }

        launcherPID.setPID(kP, kI, kD);

        if (launcherTarget <= 0.0) {
            launcherPower = 0.0;
            launcherPID.reset();
        } else {
            double feedforward = kS + kV * launcherTarget;
            double feedback = launcherPID.calculate(launcherVelocity, launcherTarget);
            double voltageComp = NOMINAL_VOLTAGE / Math.max(batteryVoltage, 1.0);
            launcherPower = Range.clip((feedforward + feedback) * voltageComp, 0.0, 1.0);
        }

        if (launcherTarget > 0.0 || lastSentPower != 0.0) {
            launcher.setPower(launcherPower);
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
            launcherPID.clearTotalError();
        }
        launcherTarget = targetTicksPerSec;
    }

    @Override
    public void spinUpLauncher() {
        setLauncherTargetVelocity(LAUNCHER_TARGET_VELOCITY);
        ensureUpdated();
    }

    @Override
    public void spinUpPollenLauncher() {
        setLauncherTargetVelocity(POLLEN_TARGET_VELOCITY);
        ensureUpdated();
    }

    @Override
    public void stopLauncher() {
        launcherTarget = 0.0;
        launcherPower = 0.0;
        launcherPID.reset();
        if (launcher != null) {
            launcher.setPower(0.0);
        }
        lastSentPower = 0.0;
    }

    @Override
    public double getLauncherVelocity() {
        ensureUpdated();
        return launcherVelocity;
    }

    @Override
    public boolean isLauncherAtSpeed() {
        return getLauncherVelocity() > LAUNCHER_MIN_VELOCITY;
    }

    @Override
    public boolean isPollenLauncherAtSpeed() {
        return getLauncherVelocity() > POLLEN_MIN_VELOCITY;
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
}
