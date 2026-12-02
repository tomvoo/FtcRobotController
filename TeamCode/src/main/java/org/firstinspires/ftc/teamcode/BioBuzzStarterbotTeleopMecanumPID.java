package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Mecanum TeleOp powered by {@link BioBuzzMecanumRobotPID} and {@link ShooterFeederCadence} for
 * live tuning of the bang-bang + feedforward + gentle PID velocity controller and ball-blocker
 * cadence modulation on FTC Dashboard (under {@code BioBuzzMecanumRobotPID},
 * {@code ShooterFeederCadence}, and {@code BioBuzzMecanumRobot} configs).
 *
 * <p>Controls match {@link BioBuzzStarterbotTeleopMecanum}:
 * <ul>
 *   <li>Left Stick Y / X: Forward/back and strafe</li>
 *   <li>Right Stick X: Rotate</li>
 *   <li>Right Trigger / Left Trigger: Sticky base intake forward / reverse (preserved across shots)</li>
 *   <li>Right Bumper: High/main launcher + modulated ball blocker &amp; cadence feeding</li>
 *   <li>Left Bumper: Pollen/low launcher + modulated ball blocker &amp; cadence feeding</li>
 *   <li>X Button: Toggle flower wedge up / down</li>
 * </ul>
 */
@TeleOp(name = "Mec BioBuzz StarterBot Teleop (Custom PID)", group = "StarterBot")
public class BioBuzzStarterbotTeleopMecanumPID extends OpMode {

    private final BioBuzzMecanumRobotPID robot = new BioBuzzMecanumRobotPID(true);

    private double baseIntakePower = 0.0;
    private long lastLoopNs = 0L;
    private double loopMs = 0.0;
    private double avgLoopMs = 0.0;
    private double maxLoopMs = 0.0;
    private static final double AVG_SMOOTHING = 0.05;

    private boolean prevXbutton = false;
    private boolean flowerWedgeDown = false;

    @Override
    public void init() {
        robot.init(hardwareMap);
        baseIntakePower = 0.0;

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addData("Status", "Initialized (Custom Shooter PID + Cadence)");
        telemetry.update();
    }

    @Override
    public void start() {
        baseIntakePower = 0.0;
        robot.getFeederCadence().reset();
        robot.spinUpLauncher();
        lastLoopNs = System.nanoTime();
        loopMs = 0.0;
        avgLoopMs = 0.0;
        maxLoopMs = 0.0;
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        loopMs = (now - lastLoopNs) / 1e6;
        lastLoopNs = now;
        avgLoopMs = (avgLoopMs == 0.0) ? loopMs : avgLoopMs + AVG_SMOOTHING * (loopMs - avgLoopMs);
        maxLoopMs = Math.max(maxLoopMs, loopMs);

        robot.clearBulkCache();

        robot.mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        // Sticky base intake: stays at last trigger direction without being overwritten by shooting.
        if (gamepad1.right_trigger != 0) {
            baseIntakePower = 1.0;
        } else if (gamepad1.left_trigger != 0) {
            baseIntakePower = -1.0;
        }

        boolean shootMain = gamepad1.right_bumper;
        boolean shootPollen = !shootMain && gamepad1.left_bumper;
        if (shootMain) {
            robot.spinUpLauncher();
        } else if (shootPollen) {
            robot.spinUpPollenLauncher();
        }

        if (gamepad1.x && !prevXbutton) {
            if (flowerWedgeDown) {
                robot.setFlowerWedgeUpPosition();
            } else {
                robot.setFlowerWedgeDownPosition();
            }
            flowerWedgeDown = !flowerWedgeDown;
        }
        prevXbutton = gamepad1.x;

        robot.update();

        boolean shootRequested = shootMain || shootPollen;
        boolean launcherReady = (shootMain && robot.isLauncherAtSpeed())
                || (shootPollen && robot.isPollenLauncherAtSpeed());
        ShooterFeederCadence.State feedState =
                robot.updateFeeder(shootRequested, launcherReady, baseIntakePower);
        double commandedIntakePower = robot.getFeederCadence().getIntakePower(baseIntakePower);

        double targetVelocity = robot.getLauncherTargetVelocity();
        double launcherVelocity = robot.getLauncherVelocity();

        telemetry.addData("target_velocity", targetVelocity);
        telemetry.addData("launcher_velocity", launcherVelocity);
        telemetry.addData("velocity_error", targetVelocity - launcherVelocity);
        telemetry.addData("launcher_power", robot.getLauncherPower());
        telemetry.addData("battery_voltage", robot.getBatteryVoltage());
        telemetry.addData("battery_voltage_raw", robot.getRawBatteryVoltage());
        telemetry.addData("bang_bang", robot.isBangBangActive());
        telemetry.addData("in_band", robot.isInSpeedBand());
        telemetry.addData("settled", robot.isLauncherSettled());
        telemetry.addData("feed_state", feedState.name());
        telemetry.addData("blocker_open", robot.getFeederCadence().shouldOpenBlocker());
        telemetry.addData("ball_blocker_open_pos", BioBuzzMecanumRobot.ballBlockerOpenPosition);
        telemetry.addData("intake_power", commandedIntakePower);
        telemetry.addData("base_intake_power", baseIntakePower);
        telemetry.addData("Motors", "LF(%.2f) RF(%.2f) LB(%.2f) RB(%.2f)",
                robot.getLeftFrontPower(), robot.getRightFrontPower(),
                robot.getLeftBackPower(), robot.getRightBackPower());
        telemetry.addData("loop_ms", loopMs);
        telemetry.addData("loop_avg_ms", avgLoopMs);
        telemetry.addData("loop_max_ms", maxLoopMs);
        telemetry.addData("loop_hz", avgLoopMs > 0.0 ? 1000.0 / avgLoopMs : 0.0);
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.stopAll();
    }
}
