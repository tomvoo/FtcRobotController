package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

/**
 * Mecanum TeleOp powered by {@link BioBuzzMecanumRobotPID} for live tuning of the custom shooter
 * PID + feedforward controller on FTC Dashboard (under {@code BioBuzzMecanumRobotPID} config).
 *
 * <p>Controls match {@link BioBuzzStarterbotTeleopMecanum}:
 * <ul>
 *   <li>Left Stick Y / X: Forward/back and strafe</li>
 *   <li>Right Stick X: Rotate</li>
 *   <li>Right Trigger / Left Trigger: Sticky intake forward / reverse (stays on once triggered)</li>
 *   <li>Right Bumper: High/main launcher + open blocker + feed when at speed</li>
 *   <li>Left Bumper: Pollen/low launcher + open blocker + feed when at speed</li>
 * </ul>
 */
@TeleOp(name = "Mec BioBuzz StarterBot Teleop (Custom PID)", group = "StarterBot")
public class BioBuzzStarterbotTeleopMecanumPID extends OpMode {

    private final BioBuzzMecanumRobotPID robot = new BioBuzzMecanumRobotPID(true);

    private double intakePower = 0.0;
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
        intakePower = 0.0;

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addData("Status", "Initialized (Custom Shooter PID)");
        telemetry.update();
    }

    @Override
    public void start() {
        intakePower = 0.0;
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

        // Intake starts off, and once triggered it stays on (matches BioBuzzStarterbotTeleopMecanum).
        if (gamepad1.right_trigger != 0) {
            intakePower = 1.0;
        } else if (gamepad1.left_trigger != 0) {
            intakePower = -1.0;
        }

        if (gamepad1.right_bumper) {
            robot.spinUpLauncher();
            robot.openBallBlocker();
        } else if (gamepad1.left_bumper) {
            robot.spinUpPollenLauncher();
            robot.openBallBlocker();
        } else {
            robot.closeBallBlocker();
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

        if (gamepad1.right_bumper && robot.isLauncherAtSpeed()) {
            robot.setWindmillPower(1.0);
            intakePower = Range.clip(intakePower + 1.0, -1.0, 1.0);
        } else if (gamepad1.left_bumper && robot.isPollenLauncherAtSpeed()) {
            robot.setWindmillPower(1.0);
            intakePower = Range.clip(intakePower + 1.0, -1.0, 1.0);
        } else {
            robot.setWindmillPower(0.0);
        }

        robot.setIntakePower(Range.clip(intakePower, -1.0, 1.0));

        telemetry.addData("target_velocity", robot.getLauncherTargetVelocity());
        telemetry.addData("launcher_velocity", robot.getLauncherVelocity());
        telemetry.addData("launcher_power", robot.getLauncherPower());
        telemetry.addData("battery_voltage", robot.getBatteryVoltage());
        telemetry.addData("intake_power", intakePower);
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
