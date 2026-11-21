package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * ============================================================================================
 *  BioBuzz StarterBot Autonomous  -  Mecanum (Encoder) version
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
 *      strafeLeft(inches);             // slide sideways to the left
 *      strafeRight(inches);            // slide sideways to the right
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
 *      strafeLeft(18);
 *      turnRight(45);
 *      shoot(5);
 *      turnLeft(45);
 *      driveBackward(24);
 *
 *  Optional speed: driveForward(10, 0.3), strafeLeft(12, 0.4), or turnLeft(90, 0.3)
 *  drives slower (0.0 to 1.0).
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
 *  2. Run strafeRight(24). Mecanum rollers slip sideways more than they roll forward, so if it
 *     went 20 inches, multiply STRAFE_CORRECTION by 24/20.
 *  3. Run turnRight(360). If the robot turned too little, raise TURN_CORRECTION; too much, lower it.
 * ============================================================================================
 */

@Autonomous(name = "Mec BioBuzz StarterBot Auto", group = "StarterBot",
        preselectTeleOp = "Mec BioBuzz StarterBot Teleop")
@Disabled
public class BioBuzzStarterbotAutoMecanum extends LinearOpMode {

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
        driveForward(70);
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
    static final double WHEEL_DIAMETER_INCHES = 96.0 / 25.4;   // 96 mm mecanum wheels

    // Distance between the centers of the left and right wheels (measure on the robot).
    static final double TRACK_WIDTH_INCHES = 15.8;

    // Fudge factors found during tuning (see top of file).
    static final double DRIVE_CORRECTION = 1.0;
    static final double STRAFE_CORRECTION = 1.1;
    static final double TURN_CORRECTION = 1.0;

    static final double DEFAULT_DRIVE_SPEED = 0.5;
    static final double DEFAULT_STRAFE_SPEED = 0.5;
    static final double DEFAULT_TURN_SPEED = 0.3;

    // Launcher speeds and PIDF live in BioBuzzMecanumRobot so auto stays synced with teleop.
    static final double LAUNCHER_SPINUP_TIMEOUT_SEC = 3.0;

    static final double INTAKE_POWER = 1.0;
    static final double DRIVE_STARTUP_GRACE_SEC = 0.05;
    static final int TARGET_TOLERANCE_TICKS = 5;

    static final double COUNTS_PER_INCH =
            (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) / (WHEEL_DIAMETER_INCHES * Math.PI)
                    * DRIVE_CORRECTION;

    static final double STRAFE_COUNTS_PER_INCH =
            (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) / (WHEEL_DIAMETER_INCHES * Math.PI)
                    * STRAFE_CORRECTION;

    // =========================================================================================
    //  HARDWARE  -  see BioBuzzMecanumRobot (matches BioBuzzStarterbotTeleopMecanum).
    // =========================================================================================

    // Once custom shooter PID is tuned, swap to: new BioBuzzMecanumRobotPID()
    private final BioBuzzMecanumRobot robot = new BioBuzzMecanumRobot();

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
        encoderDrive(speed, inches, inches, inches, inches, COUNTS_PER_INCH);
    }

    /** Drive straight backward a number of inches. */
    public void driveBackward(double inches) {
        driveBackward(inches, DEFAULT_DRIVE_SPEED);
    }

    public void driveBackward(double inches, double speed) {
        currentStep = String.format("Drive backward %.1f in", inches);
        encoderDrive(speed, -inches, -inches, -inches, -inches, COUNTS_PER_INCH);
    }

    /** Strafe sideways to the right a number of inches. */
    public void strafeRight(double inches) {
        strafeRight(inches, DEFAULT_STRAFE_SPEED);
    }

    public void strafeRight(double inches, double speed) {
        currentStep = String.format("Strafe right %.1f in", inches);
        encoderDrive(speed, inches, -inches, -inches, inches, STRAFE_COUNTS_PER_INCH);
    }

    /** Strafe sideways to the left a number of inches. */
    public void strafeLeft(double inches) {
        strafeLeft(inches, DEFAULT_STRAFE_SPEED);
    }

    public void strafeLeft(double inches, double speed) {
        currentStep = String.format("Strafe left %.1f in", inches);
        encoderDrive(speed, -inches, inches, inches, -inches, STRAFE_COUNTS_PER_INCH);
    }

    /** Spin in place counter-clockwise (left) a number of degrees. */
    public void turnLeft(double degrees) {
        turnLeft(degrees, DEFAULT_TURN_SPEED);
    }

    public void turnLeft(double degrees, double speed) {
        currentStep = String.format("Turn left %.0f deg", degrees);
        double arc = degreesToInches(degrees);
        encoderDrive(speed, -arc, arc, -arc, arc, COUNTS_PER_INCH);
    }

    /** Spin in place clockwise (right) a number of degrees. */
    public void turnRight(double degrees) {
        turnRight(degrees, DEFAULT_TURN_SPEED);
    }

    public void turnRight(double degrees, double speed) {
        currentStep = String.format("Turn right %.0f deg", degrees);
        double arc = degreesToInches(degrees);
        encoderDrive(speed, arc, -arc, arc, -arc, COUNTS_PER_INCH);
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
        robot.spinUpPollenLauncher();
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
                && !robot.isPollenLauncherAtSpeed()
                && stepTimer.seconds() < LAUNCHER_SPINUP_TIMEOUT_SEC) {
            showStatus();
        }

        currentStep = String.format("Shooting %.1f s", seconds);
        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < seconds) {
            // Only feed while the wheel is fast enough, just like teleop.
            if (robot.isPollenLauncherAtSpeed()) {
                robot.openBallBlocker();
                robot.setWindmillPower(1);
                robot.setIntakePower(0.5);   // helps push stuck elements, same as teleop
            } else {
                robot.setWindmillPower(0);
                robot.setIntakePower(0);
            }
            showStatus();
        }

        robot.closeBallBlocker();
        robot.setWindmillPower(0);
        robot.setIntakePower(0);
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

    /** Inches each wheel must travel to spin the robot this many degrees. */
    private double degreesToInches(double degrees) {
        return (Math.PI * TRACK_WIDTH_INCHES) * (degrees / 360.0) * TURN_CORRECTION;
    }

    /**
     * Move each wheel of the robot a set distance using the encoders (RUN_TO_POSITION).
     * Gives up after a timeout so a stuck robot doesn't waste the whole autonomous.
     */
    private void encoderDrive(double speed,
                              double lfInches, double rfInches,
                              double lbInches, double rbInches,
                              double countsPerInch) {
        if (!opModeIsActive()) return;

        int lfMove = (int) Math.round(lfInches * countsPerInch);
        int rfMove = (int) Math.round(rfInches * countsPerInch);
        int lbMove = (int) Math.round(lbInches * countsPerInch);
        int rbMove = (int) Math.round(rbInches * countsPerInch);

        robot.clearBulkCache();
        int lfTarget = robot.getLeftFrontPosition() + lfMove;
        int rfTarget = robot.getRightFrontPosition() + rfMove;
        int lbTarget = robot.getLeftBackPosition() + lbMove;
        int rbTarget = robot.getRightBackPosition() + rbMove;

        robot.startDriveToPosition(lfTarget, rfTarget, lbTarget, rbTarget, speed);

        // Timeout: 2 seconds plus 1 second per 10 inches of travel.
        double maxInches = Math.max(
                Math.max(Math.abs(lfInches), Math.abs(rfInches)),
                Math.max(Math.abs(lbInches), Math.abs(rbInches)));
        double timeoutSec = 2.0 + maxInches / 10.0;
        int maxMoveTicks = Math.max(
                Math.max(Math.abs(lfMove), Math.abs(rfMove)),
                Math.max(Math.abs(lbMove), Math.abs(rbMove)));
        boolean hasMove = maxMoveTicks > TARGET_TOLERANCE_TICKS;

        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < timeoutSec) {
            robot.clearBulkCache();
            boolean busy = robot.isDriveBusy();
            if (!busy && !(hasMove && stepTimer.seconds() < DRIVE_STARTUP_GRACE_SEC)) {
                break;
            }
            telemetry.addData("LF/RF target / pos", "%d/%d  %d/%d",
                    lfTarget, robot.getLeftFrontPosition(),
                    rfTarget, robot.getRightFrontPosition());
            telemetry.addData("LB/RB target / pos", "%d/%d  %d/%d",
                    lbTarget, robot.getLeftBackPosition(),
                    rbTarget, robot.getRightBackPosition());
            showStatus();
        }

        robot.finishDriveToPosition();

        sleep(100);   // let the robot settle before the next command
    }

    private void stopEverything() {
        robot.stopAll();
    }

    private void showStatus() {
        robot.update();
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Step", currentStep);
        telemetry.addData("Time", "%.1f s", runtime.seconds());
        telemetry.addData("Launcher velocity", "%.0f", robot.getLauncherVelocity());
        telemetry.update();
    }
}
