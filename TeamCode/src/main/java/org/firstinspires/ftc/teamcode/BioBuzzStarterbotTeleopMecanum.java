/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:
 *
 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.
 *
 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

/*
 * This file includes a teleop (driver-controlled) file for the goBILDA® StarterBot with Mecanum
 * Wheels for the 2026-2027 FIRST® Tech Challenge. On top of a mecanum wheel drivetrain, it uses
 * one motor driving an intake roller, two servos which pull elements out of corners, and a high-speed
 * launcher motor.
 *
 * All of the hardware setup (config names, motor directions, launcher velocity and PIDF) lives in
 * BioBuzzMecanumRobot, which is shared with the Mecanum autonomous OpModes. This file turns gamepad
 * input into calls on that robot.
 */

@TeleOp(name = "Mec BioBuzz StarterBot Teleop", group = "StarterBot")
@Disabled
public class BioBuzzStarterbotTeleopMecanum extends OpMode {

    // Once custom shooter PID is tuned, swap to: new BioBuzzMecanumRobotPID()
    private final BioBuzzMecanumRobot robot = new BioBuzzMecanumRobot();

    // Create a variable to set to the intake.
    double intakePower;

    /*
     * Code to run ONCE when the driver hits INIT
     */
    @Override
    public void init() {
        robot.init(hardwareMap);
        intakePower = 0.0;

        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

        /*
         * Tell the driver that initialization is complete.
         */
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit START
     */
    @Override
    public void init_loop() {
    }

    /*
     * Code to run ONCE when the driver hits START
     */
    @Override
    public void start() {
        intakePower = 0.0;
        robot.spinUpLauncher();
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop() {
        /*
         * Moving the left joystick forwards/back drives forwards/back, moving the left joystick
         * left/right strafes sideways, and moving the right joystick left/right rotates.
         * Note, moving the joystick forward on most gamepads results in a negative signal, so
         * we invert it before passing it to the function.
         */
        robot.mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        /*
         * Intake starts off, but once we trigger it, it stays on (sticky forward/reverse).
         * We use a member variable so launch() can also adjust intakePower before writing to the
         * motor and servos once per loop.
         */
        if (gamepad1.right_trigger != 0) {
            intakePower = 1.0;
        } else if (gamepad1.left_trigger != 0) {
            intakePower = -1.0;
        }

        launch();

        /*
         * Set intake motor and corner servos once per loop after launch() has run.
         */
        robot.setIntakePower(Range.clip(intakePower, -1.0, 1.0));

        /*
         * Show motor powers and telemetry on the Driver Station and FTC Dashboard.
         */
        telemetry.addData("Motors", "left (%.2f), right (%.2f)",
                robot.getLeftFrontPower(), robot.getRightFrontPower());
        telemetry.addData("Triggers", "left (%.2f, right (%.2f)",
                gamepad1.left_trigger, gamepad1.right_trigger);
        telemetry.addData("intake_power", intakePower);
        telemetry.update();
    }

    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop() {
        robot.stopAll();
    }

    void launch() {
        if (gamepad1.right_bumper) {
            robot.spinUpLauncher();
            robot.openBallBlocker();
        } else if (gamepad1.left_bumper) {
            robot.spinUpPollenLauncher();
            robot.openBallBlocker();
        } else {
            robot.closeBallBlocker();
        }

        robot.update();
        double velocity = robot.getLauncherVelocity();

        /*
         * Feed with the windmill servo only while holding a shoot bumper and above minimum speed.
         * Also boost intake forward to help clear elements in the hopper.
         */
        if (gamepad1.right_bumper && velocity > BioBuzzMecanumRobot.LAUNCHER_MIN_VELOCITY) {
            robot.setWindmillPower(1.0);
            intakePower = Range.clip(intakePower + 1.0, -1.0, 1.0);
        } else if (gamepad1.left_bumper && velocity > BioBuzzMecanumRobot.POLLEN_MIN_VELOCITY) {
            robot.setWindmillPower(1.0);
            intakePower = Range.clip(intakePower + 1.0, -1.0, 1.0);
        } else {
            robot.setWindmillPower(0.0);
        }

        telemetry.addData("launcher_velocity", velocity);
    }
}
