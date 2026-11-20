package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/*
 * ============================================================================================
 *  BioBuzz StarterBot Autonomous  -  IMU (gyro) version
 * ============================================================================================
 *
 *  TWO OPMODES, ONE FILE
 *  ---------------------
 *  The field is symmetric, so there is no red/blue choice. Instead there is one routine per
 *  STARTING POSITION, and each one shows up as its own OpMode on the Driver Station:
 *
 *      "BioBuzz IMU Auto - Shooting Start"  -> runs runShootingStartAuto()
 *      "BioBuzz IMU Auto - Parking Start"   -> runs runParkingStartAuto()
 *
 *  Both routines live right below, so all auto editing happens in this one file.
 *  (BioBuzzStarterbotAutoIMUParking.java only tells the Driver Station which routine to run.)
 *
 *  Same commands as BioBuzzStarterbotAuto, but turns and straight drives use the Control Hub's
 *  built-in IMU to control the robot's heading instead of trusting the wheel encoders.
 *
 *  WHY: a tank drive scrubs its wheels sideways when it spins in place, so the encoders say
 *  "I turned 90 degrees" when the robot really turned 80 or 100. The IMU measures the actual
 *  rotation of the robot, so the turn keeps going until the robot is really pointing the right way.
 *
 *  HOW HEADING WORKS IN THIS FILE
 *  ------------------------------
 *  When START is pressed the robot's heading is set to 0. Every turn changes a "target heading":
 *      turnLeft(90)   -> target goes up by 90   (counter-clockwise is positive)
 *      turnRight(90)  -> target goes down by 90
 *  Because turns add to the target (instead of "turn 90 from wherever I ended up"), small errors
 *  do NOT pile up over the routine. Straight drives also steer to hold the target heading, so
 *  if a wheel slips while driving the robot corrects itself.
 *
 *  Available commands:
 *
 *      driveForward(inches);           // drive straight forward, holding heading
 *      driveBackward(inches);          // drive straight backward, holding heading
 *      turnLeft(degrees);              // spin counter-clockwise (uses IMU)
 *      turnRight(degrees);             // spin clockwise (uses IMU)
 *      faceHeading(degrees);           // turn to face an exact heading (0 = start direction,
 *                                      //   90 = quarter-turn left of start, -90 = right of start)
 *      intake(seconds);                // run the intake (motor + corner servos)
 *      shoot(seconds);                 // spin up the launcher, then feed for this many seconds
 *      spinUpLauncher();               // start the launcher early (e.g. while driving)
 *      stopLauncher();                 // turn the launcher off
 *      waitSeconds(seconds);           // do nothing for a bit
 *
 *  Optional speed: driveForward(10, 0.3) or turnLeft(90, 0.3) (0.0 to 1.0).
 *
 *  NOTE: degrees here are REAL degrees. If the original encoder auto used numbers like 86 to
 *  make up for scrubbing, you probably want 90 here.
 *
 *  CHECK THE IMU FIRST
 *  -------------------
 *  After INIT, the Driver Station shows "Heading". Rotate the robot by hand counter-clockwise
 *  (to the left, seen from above): the number must go UP. If it goes down, or barely changes when
 *  you rotate, the hub orientation below (LOGO_DIRECTION / USB_DIRECTION) is wrong.
 *
 *  TUNING THE TURN  (values can be changed live in FTC Dashboard under BioBuzzStarterbotAutoIMU)
 *  ---------------
 *  - Robot stops short / creeps slowly at the end:  raise TURN_MIN_POWER (try 0.12 - 0.20).
 *  - Robot wiggles back and forth around the target: lower TURN_GAIN or TURN_MIN_POWER.
 *  - Turn is slow overall: raise TURN_GAIN, or pass a higher speed to turnLeft/turnRight.
 *  - Robot weaves while driving straight: lower DRIVE_HEADING_GAIN.
 * ============================================================================================
 */

@Config
@Autonomous(name = "BioBuzz IMU Auto - Shooting Start", group = "StarterBot",
        preselectTeleOp = "BioBuzz StarterBot Teleop")
@Disabled
public class BioBuzzStarterbotAutoIMU extends LinearOpMode {

    // =========================================================================================
    //  AUTONOMOUS ROUTINES  -  The team edits these two methods.
    // =========================================================================================

    /** Robot starts at the SHOOTING position. (Was the BLUE routine; RED had no waitSeconds.) */
    protected void runShootingStartAuto() {
        shoot(8);
        driveBackward(12);
        turnRight(90);
        driveForward(30);
        turnRight(90);
        driveForward(70);
        turnLeft(90);
        driveForward(12);
    }

    /** Robot starts at the PARKING position. Empty for now - experiment here! */
    protected void runParkingStartAuto() {
        // Example ideas:
           driveBackward(12);
           turnLeft(90);
           driveForward(42);
        //   shoot(5);
    }

    /**
     * Which routine this OpMode runs. BioBuzzStarterbotAutoIMUParking overrides this to run
     * runParkingStartAuto() instead. Students don't need to change this.
     */
    protected void runRoutine() {
        runShootingStartAuto();
    }

    /** Shown on the Driver Station so you can double-check you picked the right OpMode. */
    protected String startPositionName() {
        return "SHOOTING";
    }

    // =========================================================================================
    //  IMU / HEADING SETTINGS
    // =========================================================================================

    // How the Control Hub is mounted on the robot.
    static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIRECTION =
            RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
    static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIRECTION =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

    // Turn control. Power = error (degrees) * TURN_GAIN, limited to the turn speed.
    // Example: 20 degrees left to go * 0.015 = 0.30 power. Slows down as it gets close.
    public static double TURN_GAIN = 0.015;
    // Smallest power that still actually rotates the robot (tank drives need a fair bit
    // because of scrubbing). Too low = robot stalls just short of the target.
    public static double TURN_MIN_POWER = 0.10;
    // The turn is "done" once the heading is within this many degrees...
    public static double TURN_TOLERANCE_DEG = 1.0;
    // ...and has stayed there for this long (lets the robot stop wobbling).
    public static double TURN_SETTLE_SEC = 0.15;

    // Steering while driving straight. Correction = heading error (degrees) * DRIVE_HEADING_GAIN.
    public static double DRIVE_HEADING_GAIN = 0.03;

    // =========================================================================================
    //  ROBOT SETTINGS  -  same as BioBuzzStarterbotAuto.
    // =========================================================================================

    static final double COUNTS_PER_MOTOR_REV = 537.7;
    static final double DRIVE_GEAR_REDUCTION = 1.0;
    static final double WHEEL_DIAMETER_INCHES = 96.0 / 25.4;   // 96 mm wheels

    static final double DRIVE_CORRECTION = 1.0;

    static final double DEFAULT_DRIVE_SPEED = 0.5;
    static final double DEFAULT_TURN_SPEED = 0.4;

    static final double LAUNCHER_SPINUP_TIMEOUT_SEC = 3.0;
    static final double INTAKE_POWER = 1.0;

    static final double COUNTS_PER_INCH =
            (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) / (WHEEL_DIAMETER_INCHES * Math.PI)
                    * DRIVE_CORRECTION;

    // =========================================================================================
    //  HARDWARE
    // =========================================================================================

    private final BioBuzzRobot robot = new BioBuzzRobot();
    private IMU imu;

    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime stepTimer = new ElapsedTime();

    private String currentStep = "Waiting";

    // Heading bookkeeping. These are "unwrapped": turning left twice by 270 gives 540, not 180,
    // so turnLeft(360) really does a full circle.
    private double targetHeading = 0;
    private double lastRawYaw = 0;
    private double totalHeading = 0;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        initHardware();

        while (opModeInInit()) {
            telemetry.addData("START POSITION", startPositionName());
            telemetry.addData("Heading", "%.1f deg  (turn robot LEFT by hand: should go UP)",
                    imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
            telemetry.addLine("Press START when ready");
            telemetry.update();
        }

        if (isStopRequested()) return;
        runtime.reset();

        // Whatever way the robot is pointing at START is heading 0.
        resetHeading();

        runRoutine();

        stopEverything();
        currentStep = "Done";
        showStatus();
    }

    private void initHardware() {
        robot.init(hardwareMap);
        robot.resetDriveEncoders();

        // "imu" is the default name of the Control Hub's built-in IMU in the robot configuration.
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO_DIRECTION, USB_DIRECTION)));
        imu.resetYaw();
    }

    // =========================================================================================
    //  COMMANDS
    // =========================================================================================

    /** Drive straight forward a number of inches, holding the current target heading. */
    public void driveForward(double inches) {
        driveForward(inches, DEFAULT_DRIVE_SPEED);
    }

    public void driveForward(double inches, double speed) {
        currentStep = String.format("Drive forward %.1f in", inches);
        gyroDrive(speed, inches);
    }

    /** Drive straight backward a number of inches, holding the current target heading. */
    public void driveBackward(double inches) {
        driveBackward(inches, DEFAULT_DRIVE_SPEED);
    }

    public void driveBackward(double inches, double speed) {
        currentStep = String.format("Drive backward %.1f in", inches);
        gyroDrive(speed, -inches);
    }

    /** Spin counter-clockwise (left) a number of degrees. */
    public void turnLeft(double degrees) {
        turnLeft(degrees, DEFAULT_TURN_SPEED);
    }

    public void turnLeft(double degrees, double speed) {
        currentStep = String.format("Turn left %.0f deg", degrees);
        gyroTurn(targetHeading + degrees, speed);
    }

    /** Spin clockwise (right) a number of degrees. */
    public void turnRight(double degrees) {
        turnRight(degrees, DEFAULT_TURN_SPEED);
    }

    public void turnRight(double degrees, double speed) {
        currentStep = String.format("Turn right %.0f deg", degrees);
        gyroTurn(targetHeading - degrees, speed);
    }

    /**
     * Turn to face an exact heading, measured from the direction the robot faced at START.
     * 0 = starting direction, 90 = quarter-turn left, -90 = quarter-turn right, 180 = backwards.
     * Takes the shortest way around.
     */
    public void faceHeading(double degrees) {
        faceHeading(degrees, DEFAULT_TURN_SPEED);
    }

    public void faceHeading(double degrees, double speed) {
        currentStep = String.format("Face heading %.0f deg", degrees);
        double current = getHeading();
        gyroTurn(current + wrapDegrees(degrees - current), speed);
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

    /** Start the launcher spinning without feeding. */
    public void spinUpLauncher() {
        robot.spinUpLauncher();
    }

    /** Turn the launcher off. */
    public void stopLauncher() {
        robot.stopLauncher();
    }

    /** Spin the launcher up to speed, then feed for the given number of seconds. */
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
            if (robot.isLauncherAtSpeed()) {
                robot.openBallBlocker();
                robot.setWindmillPower(1);
                robot.setIntakePower(0.5);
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
    //  IMU HELPERS
    // =========================================================================================

    /** Make the robot's current direction heading 0. */
    private void resetHeading() {
        imu.resetYaw();
        lastRawYaw = 0;
        totalHeading = 0;
        targetHeading = 0;
    }

    /**
     * Robot heading in degrees, counter-clockwise positive. The IMU itself only reports
     * -180..180, so we add up the change since the last reading to keep counting past 180.
     */
    private double getHeading() {
        double raw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        totalHeading += wrapDegrees(raw - lastRawYaw);
        lastRawYaw = raw;
        return totalHeading;
    }

    /** Wrap an angle into the range -180..180. */
    private static double wrapDegrees(double degrees) {
        while (degrees > 180) degrees -= 360;
        while (degrees <= -180) degrees += 360;
        return degrees;
    }

    // =========================================================================================
    //  DRIVE HELPERS
    // =========================================================================================

    /**
     * Spin in place until the IMU says we are pointing at newTarget (unwrapped degrees).
     * Power is proportional to how far there is left to go, so the robot slows down as it
     * gets close instead of overshooting.
     */
    private void gyroTurn(double newTarget, double maxSpeed) {
        targetHeading = newTarget;
        if (!opModeIsActive()) return;

        maxSpeed = Math.abs(maxSpeed);
        double startError = Math.abs(targetHeading - getHeading());
        // Timeout: 1.5 seconds plus 1 second per 45 degrees.
        double timeoutSec = 1.5 + startError / 45.0;

        ElapsedTime settleTimer = new ElapsedTime();
        boolean settling = false;

        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < timeoutSec) {
            double error = targetHeading - getHeading();   // + means we need to turn left
            double power;

            if (Math.abs(error) <= TURN_TOLERANCE_DEG) {
                power = 0;
                if (!settling) {
                    settling = true;
                    settleTimer.reset();
                } else if (settleTimer.seconds() >= TURN_SETTLE_SEC) {
                    break;
                }
            } else {
                settling = false;
                power = Range.clip(error * TURN_GAIN, -maxSpeed, maxSpeed);
                if (Math.abs(power) < TURN_MIN_POWER) {
                    power = Math.signum(error) * TURN_MIN_POWER;
                }
            }

            // Positive power = left side backward, right side forward = counter-clockwise.
            robot.setDrivePower(-power, power);

            telemetry.addData("Target heading", "%.1f", targetHeading);
            telemetry.addData("Heading error", "%.1f", error);
            telemetry.addData("Turn power", "%.2f", power);
            showStatus();
        }

        robot.stopDrive();
        sleep(100);   // let the robot settle before the next command
    }

    /**
     * Drive straight a set distance using the encoders (RUN_TO_POSITION), while using the IMU
     * to steer back onto targetHeading if the robot starts to drift.
     */
    private void gyroDrive(double speed, double inches) {
        if (!opModeIsActive()) return;

        speed = Math.abs(speed);
        int move = (int) Math.round(inches * COUNTS_PER_INCH);
        int leftTarget = robot.getLeftPosition() + move;
        int rightTarget = robot.getRightPosition() + move;

        robot.startDriveToPosition(leftTarget, rightTarget, speed);

        // Timeout: 2 seconds plus 1 second per 10 inches of travel.
        double timeoutSec = 2.0 + Math.abs(inches) / 10.0;
        stepTimer.reset();
        while (opModeIsActive()
                && robot.isDriveBusy()
                && stepTimer.seconds() < timeoutSec) {

            double error = targetHeading - getHeading();
            // Don't let the correction be bigger than half the drive speed, so neither side
            // ever stops or reverses.
            double steer = Range.clip(error * DRIVE_HEADING_GAIN, -speed / 2, speed / 2);

            // In RUN_TO_POSITION the motor picks its own direction and only uses the size of
            // the power. Going backward, the side that needs to speed up is swapped.
            if (inches < 0) steer = -steer;

            robot.setDrivePower(speed - steer, speed + steer);

            telemetry.addData("Left  target / pos", "%d / %d", leftTarget, robot.getLeftPosition());
            telemetry.addData("Right target / pos", "%d / %d", rightTarget, robot.getRightPosition());
            telemetry.addData("Heading error", "%.1f", error);
            showStatus();
        }

        robot.finishDriveToPosition();
        sleep(100);
    }

    private void stopEverything() {
        robot.stopAll();
    }

    private void showStatus() {
        telemetry.addData("Start position", startPositionName());
        telemetry.addData("Step", currentStep);
        telemetry.addData("Time", "%.1f s", runtime.seconds());
        telemetry.addData("Heading", "%.1f deg", totalHeading);
        telemetry.addData("Launcher velocity", "%.0f", robot.getLauncherVelocity());
        telemetry.update();
    }
}
