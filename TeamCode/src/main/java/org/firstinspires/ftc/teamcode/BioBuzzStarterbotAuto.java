package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * ============================================================================================
 *  BioBuzz StarterBot Autonomous
 * ============================================================================================
 *
 *  HOW TO WRITE AN AUTONOMOUS ROUTINE
 *  ----------------------------------
 *  Scroll down to runBlueAuto() and runRedAuto(). Each one is just a list of commands that run
 *  in order, top to bottom. Each command finishes before the next one starts.
 *
 *  Available commands:
 *
 *      driveForward(inches);           // drive straight forward
 *      driveBackward(inches);          // drive straight backward
 *      turnLeft(degrees);              // spin in place counter-clockwise
 *      turnRight(degrees);             // spin in place clockwise
 *      intake(seconds);                // run the intake (motor + corner servos)
 *      shoot(seconds);                 // spin up the launcher, then feed for this many seconds
 *      spinUpLauncher();               // start the launcher early (e.g. while driving)
 *      stopLauncher();                 // turn the launcher off
 *      waitSeconds(seconds);           // do nothing for a bit
 *
 *  Example:
 *      driveForward(10);
 *      turnRight(45);
 *      shoot(5);
 *      turnLeft(45);
 *      driveBackward(24);
 *
 *  Optional speed: driveForward(10, 0.3) or turnLeft(90, 0.3) drives slower (0.0 to 1.0).
 *
 *  CHOOSING AN ALLIANCE
 *  --------------------
 *  After pressing INIT, press X on gamepad 1 for BLUE or B for RED. The current choice is shown
 *  on the Driver Station. Then press START.
 *
 *  TUNING (do this first!)
 *  -----------------------
 *  1. Run driveForward(24). Measure how far the robot actually went. If it went 20 inches,
 *     multiply DRIVE_CORRECTION by 24/20.
 *  2. Run turnRight(360). If the robot turned too little, raise TURN_CORRECTION; too much, lower it.
 * ============================================================================================
 */

@Autonomous(name = "BioBuzz StarterBot Auto", group = "StarterBot",
        preselectTeleOp = "BioBuzz StarterBot Teleop")
@Disabled
public class BioBuzzStarterbotAuto extends LinearOpMode {

    // =========================================================================================
    //  AUTONOMOUS ROUTINES  -  The team edits these two methods.
    // =========================================================================================

    private void runBlueAuto() {
        waitSeconds(10);
        shoot(8);
        driveBackward(12);
        turnRight(86);
        driveForward(30);
        turnRight(86);
        driveForward(70);
        turnLeft(86);
        driveForward(8);
    }

    private void runRedAuto() {
        shoot(8);
        driveBackward(12);
        turnRight(86);
        driveForward(30);
        turnRight(96);
        driveForward(70 );
        turnLeft(86);
        driveForward(8);

    }

    // =========================================================================================
    //  ROBOT SETTINGS  -  Change these to match the robot. Students normally don't need to
    //  go below this section.
    // =========================================================================================

    // Drive motor encoder counts per wheel revolution.
    // goBILDA 5203 Yellow Jacket 19.2:1 (312 RPM) = 537.7. Check the label on your motor!
    static final double COUNTS_PER_MOTOR_REV = 537.7;
    static final double DRIVE_GEAR_REDUCTION = 1.0;      // >1.0 if there are gears/belts after the motor
    static final double WHEEL_DIAMETER_INCHES = 96.0 / 25.4;   // 96 mm wheels

    // Distance between the centers of the left and right wheels (measure on the robot).
    static final double TRACK_WIDTH_INCHES = 15.8;

    // Fudge factors found during tuning (see top of file). Start at 1.0.
    static final double DRIVE_CORRECTION = 1.0;
    static final double TURN_CORRECTION = 1.0;

    static final double DEFAULT_DRIVE_SPEED = 0.5;
    static final double DEFAULT_TURN_SPEED = 0.3;

    // Launcher speeds and PIDF live in BioBuzzRobot so teleop and auto always match.
    static final double LAUNCHER_SPINUP_TIMEOUT_SEC = 3.0;

    static final double INTAKE_POWER = 1.0;

    static final double COUNTS_PER_INCH =
            (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) / (WHEEL_DIAMETER_INCHES * Math.PI)
                    * DRIVE_CORRECTION;

    // =========================================================================================
    //  HARDWARE  -  shared with BioBuzzStarterbotTeleop, see BioBuzzRobot.
    // =========================================================================================

    private final BioBuzzRobot robot = new BioBuzzRobot();

    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime stepTimer = new ElapsedTime();

    private static final String BLUE = "BLUE";
    private static final String RED = "RED";
    private String alliance = BLUE;
    private String currentStep = "Waiting";

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        initHardware();

        // Alliance selection while waiting for START.
        while (opModeInInit()) {
            if (gamepad1.x) alliance = BLUE;
            if (gamepad1.b) alliance = RED;
            telemetry.addLine("Press X for BLUE, B for RED");
            telemetry.addData("ALLIANCE", alliance);
            telemetry.addLine("Press START when ready");
            telemetry.update();
        }

        if (isStopRequested()) return;
        runtime.reset();

        if (alliance.equals(BLUE)) {
            runBlueAuto();
        } else {
            runRedAuto();
        }

        stopEverything();
        currentStep = "Done";
        showStatus();
    }

    private void initHardware() {
        robot.init(hardwareMap);
        robot.resetDriveEncoders();
    }

    // =========================================================================================
    //  COMMANDS  -  the building blocks used in runBlueAuto() / runRedAuto().
    // =========================================================================================

    /** Drive straight forward a number of inches. */
    public void driveForward(double inches) {
        driveForward(inches, DEFAULT_DRIVE_SPEED);
    }

    public void driveForward(double inches, double speed) {
        currentStep = String.format("Drive forward %.1f in", inches);
        encoderDrive(speed, inches, inches);
    }

    /** Drive straight backward a number of inches. */
    public void driveBackward(double inches) {
        driveBackward(inches, DEFAULT_DRIVE_SPEED);
    }

    public void driveBackward(double inches, double speed) {
        currentStep = String.format("Drive backward %.1f in", inches);
        encoderDrive(speed, -inches, -inches);
    }

    /** Spin in place counter-clockwise (left) a number of degrees. */
    public void turnLeft(double degrees) {
        turnLeft(degrees, DEFAULT_TURN_SPEED);
    }

    public void turnLeft(double degrees, double speed) {
        currentStep = String.format("Turn left %.0f deg", degrees);
        double arc = degreesToInches(degrees);
        encoderDrive(speed, -arc, arc);
    }

    /** Spin in place clockwise (right) a number of degrees. */
    public void turnRight(double degrees) {
        turnRight(degrees, DEFAULT_TURN_SPEED);
    }

    public void turnRight(double degrees, double speed) {
        currentStep = String.format("Turn right %.0f deg", degrees);
        double arc = degreesToInches(degrees);
        encoderDrive(speed, arc, -arc);
    }

    /** Run the intake for a number of seconds. */
    public void intake(double seconds) {
        currentStep = String.format("Intake %.1f s", seconds);
        robot.setIntakePower(INTAKE_POWER);
        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < seconds) {
            showStatus();
        }
        robot.setIntakePower(0);
    }

    /** Start the launcher spinning without feeding. Useful before driving to the shooting spot. */
    public void spinUpLauncher() {
        robot.spinUpLauncher();
    }

    /** Turn the launcher off. */
    public void stopLauncher() {
        robot.stopLauncher();
    }

    /**
     * Spin the launcher up to speed (waits up to LAUNCHER_SPINUP_TIMEOUT_SEC), then feed for
     * the given number of seconds. Works the same way as holding the right bumper in teleop.
     */
    public void shoot(double seconds) {
        currentStep = "Spinning up launcher";
        spinUpLauncher();
        robot.closeBallBlocker();
        stepTimer.reset();
        while (opModeIsActive()
                && !robot.isLauncherAtSpeed()
                && stepTimer.seconds() < LAUNCHER_SPINUP_TIMEOUT_SEC) {
            showStatus();
        }

        currentStep = String.format("Shooting %.1f s", seconds);
        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < seconds) {
            // Only feed while the wheel is fast enough, just like teleop.
            if (robot.isLauncherAtSpeed()) {
                robot.setWindmillPower(1);
                robot.openBallBlocker();
                robot.setIntakePower(0.5);   // helps push stuck elements, same as teleop
            } else {
                robot.setWindmillPower(0);
                robot.setIntakePower(0);
            }
            showStatus();
        }

        robot.setWindmillPower(0);
        robot.setIntakePower(0);
        robot.closeBallBlocker();
        stopLauncher();
    }

    /** Pause for a number of seconds. */
    public void waitSeconds(double seconds) {
        currentStep = String.format("Wait %.1f s", seconds);
        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < seconds) {
            showStatus();
        }
    }

    // =========================================================================================
    //  HELPERS
    // =========================================================================================

    /** Inches each wheel must travel (in opposite directions) to spin the robot this many degrees. */
    private double degreesToInches(double degrees) {
        return (Math.PI * TRACK_WIDTH_INCHES) * (degrees / 360.0) * TURN_CORRECTION;
    }

    /**
     * Move each side of the robot a set distance using the encoders (RUN_TO_POSITION).
     * Gives up after a timeout so a stuck robot doesn't waste the whole autonomous.
     */
    private void encoderDrive(double speed, double leftInches, double rightInches) {
        if (!opModeIsActive()) return;

        int leftTarget = robot.getLeftPosition() + (int) Math.round(leftInches * COUNTS_PER_INCH);
        int rightTarget = robot.getRightPosition() + (int) Math.round(rightInches * COUNTS_PER_INCH);

        robot.startDriveToPosition(leftTarget, rightTarget, speed);

        // Timeout: 2 seconds plus 1 second per 10 inches of travel.
        double timeoutSec = 2.0 + Math.max(Math.abs(leftInches), Math.abs(rightInches)) / 10.0;
        stepTimer.reset();
        while (opModeIsActive()
                && robot.isDriveBusy()
                && stepTimer.seconds() < timeoutSec) {
            telemetry.addData("Left  target / pos", "%d / %d", leftTarget, robot.getLeftPosition());
            telemetry.addData("Right target / pos", "%d / %d", rightTarget, robot.getRightPosition());
            showStatus();
        }

        robot.finishDriveToPosition();

        sleep(100);   // let the robot settle before the next command
    }

    private void stopEverything() {
        robot.stopAll();
    }

    private void showStatus() {
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Step", currentStep);
        telemetry.addData("Time", "%.1f s", runtime.seconds());
        telemetry.addData("Launcher velocity", "%.0f", robot.getLauncherVelocity());
        telemetry.update();
    }
}
