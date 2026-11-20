package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

/*
 * Same driver controls as BioBuzzStarterbotTeleop, but the launcher is run by our OWN control
 * loop (FTCLib PIDController + feedforward) instead of the motor's built-in velocity PIDF, and
 * all hub reads are bulk-cached so each loop costs as few hub transactions as possible.
 *
 * Controls (unchanged):
 *   gamepad1 left stick Y   - drive forward/back
 *   gamepad1 right stick X  - turn
 *   gamepad1 right trigger  - intake in
 *   gamepad1 left trigger   - intake out
 *   gamepad1 right bumper   - feed (only once launcher is at speed)
 *
 * --- How the launcher control works ---
 *   power = kS + kV * target            <- feedforward: the power we EXPECT to need
 *         + PID(measured, target)       <- feedback: corrects whatever feedforward got wrong
 *   then scaled by (NOMINAL_VOLTAGE / battery voltage) so a tired battery still hits speed.
 *
 * --- Tuning (FTC Dashboard -> Config -> BioBuzzStarterbotTeleopPID, changes apply live) ---
 *   1. Set kP = kI = kD = 0. Raise kV until the launcher settles just under the target.
 *      (Start: kV ~= 1 / max ticks-per-second of the motor.) Add a little kS if it won't
 *      start spinning at low targets.
 *   2. Raise kP until it recovers quickly after a shot without oscillating.
 *   3. Only add kI if it still sits slightly below target. kD is rarely needed for a flywheel.
 *   Graph "target_velocity" vs "launcher_velocity" on the Dashboard to see the effect.
 *   The default gains below are starting guesses, not tuned values.
 */
@Config
@TeleOp(name = "BioBuzz StarterBot Teleop (Custom PID)", group = "StarterBot")
@Disabled
public class BioBuzzStarterbotTeleopPID extends OpMode {

    // ---- Tunable from FTC Dashboard ----
    public static double kP = 0.002;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kV = 0.00038;   // power per (tick/sec) of target
    public static double kS = 0.03;      // power to overcome friction
    public static double NOMINAL_VOLTAGE = 12.0;
    public static double VOLTAGE_READ_INTERVAL_MS = 500; // voltage isn't in the bulk read; poll it slowly

    private final BioBuzzRobot robot = new BioBuzzRobot();

    private DcMotorEx launcher;
    private VoltageSensor batteryVoltageSensor;
    private List<LynxModule> hubs;
    private final PIDController launcherPID = new PIDController(kP, kI, kD);

    private double intakePower;
    private double launcherTarget;      // ticks per second
    private double launcherVelocity;    // ticks per second, read once per loop from bulk cache
    private double launcherPower;
    private double batteryVoltage = 12.0;
    private long lastVoltageReadNs = 0;

    // Loop timing
    private long lastLoopNs = 0;
    private double loopMs = 0;
    private double avgLoopMs = 0;
    private double maxLoopMs = 0;
    private static final double AVG_SMOOTHING = 0.05; // exponential moving average weight

    @Override
    public void init() {
        robot.init(hardwareMap);

        // Grab the same launcher motor BioBuzzRobot uses and take over control of it.
        // RUN_WITHOUT_ENCODER means setPower() goes straight to the motor (no built-in velocity
        // PID fighting ours). The encoder still counts, so getVelocity() keeps working.
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher.setPower(0);

        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();
        batteryVoltage = batteryVoltageSensor.getVoltage();

        // Bulk reads: in MANUAL mode each hub answers ALL encoder/velocity/digital reads with one
        // transaction, cached until we clear it. We clear it exactly once at the top of loop().
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void start() {
        launcherTarget = BioBuzzRobot.LAUNCHER_TARGET_VELOCITY;
        launcherPID.reset();
        lastLoopNs = System.nanoTime();
    }

    @Override
    public void loop() {
        // ---- Loop timer ----
        long now = System.nanoTime();
        loopMs = (now - lastLoopNs) / 1e6;
        lastLoopNs = now;
        avgLoopMs = (avgLoopMs == 0) ? loopMs : avgLoopMs + AVG_SMOOTHING * (loopMs - avgLoopMs);
        maxLoopMs = Math.max(maxLoopMs, loopMs);

        // ---- Bulk read: one fresh snapshot of every hub for this loop ----
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        launcherVelocity = launcher.getVelocity();

        if (now - lastVoltageReadNs > VOLTAGE_READ_INTERVAL_MS * 1e6) {
            batteryVoltage = batteryVoltageSensor.getVoltage();
            lastVoltageReadNs = now;
        }

        // ---- Driver controls (same as BioBuzzStarterbotTeleop) ----
        robot.arcadeDrive(-gamepad1.left_stick_y, gamepad1.right_stick_x);
        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;

        updateLauncher();
        launch();

        robot.setIntakePower(intakePower);

        // ---- Telemetry ----
        telemetry.addData("target_velocity", launcherTarget);
        telemetry.addData("launcher_velocity", launcherVelocity);
        telemetry.addData("launcher_power", launcherPower);
        telemetry.addData("battery_voltage", batteryVoltage);
        telemetry.addData("Motors", "left (%.2f), right (%.2f)", robot.getLeftPower(), robot.getRightPower());
        telemetry.addData("loop_ms", loopMs);
        telemetry.addData("loop_avg_ms", avgLoopMs);
        telemetry.addData("loop_max_ms", maxLoopMs);
        telemetry.addData("loop_hz", avgLoopMs > 0 ? 1000.0 / avgLoopMs : 0);
        telemetry.update();
    }

    /*
     * Our custom launcher velocity controller. Runs every loop.
     */
    private void updateLauncher() {
        // Pick up any gain changes made on the Dashboard.
        launcherPID.setPID(kP, kI, kD);

        if (launcherTarget <= 0) {
            launcherPower = 0;
            launcherPID.reset();
        } else {
            double feedforward = kS + kV * launcherTarget;
            double feedback = launcherPID.calculate(launcherVelocity, launcherTarget);
            double voltageComp = NOMINAL_VOLTAGE / Math.max(batteryVoltage, 1.0);
            // Clamp to 0..1: never drive the flywheel backwards to slow it down, just let it coast.
            launcherPower = Range.clip((feedforward + feedback) * voltageComp, 0.0, 1.0);
        }
        launcher.setPower(launcherPower);
    }

    void launch() {
        boolean launcherAtSpeed = launcherVelocity > BioBuzzRobot.LAUNCHER_MIN_VELOCITY;

        if (gamepad1.right_bumper && launcherAtSpeed) {
            robot.openBallBlocker();
            robot.setWindmillPower(1);
            intakePower += 1.0;
        } else {
            robot.closeBallBlocker();
            robot.setWindmillPower(0);
        }
    }

    @Override
    public void stop() {
        launcherTarget = 0;
        launcher.setPower(0);
        // Not robot.stopAll(): that calls launcher.setVelocity(), which belongs to the built-in
        // velocity controller we've switched off.
        robot.stopDrive();
        robot.setIntakePower(0);
        robot.setWindmillPower(0);
    }
}
