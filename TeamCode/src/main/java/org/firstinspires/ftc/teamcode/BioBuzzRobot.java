package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * All of the BioBuzz StarterBot hardware in one place. Both BioBuzzStarterbotTeleop and
 * BioBuzzStarterbotAuto create one of these and call its methods instead of talking to the
 * motors and servos directly. That way a config name, motor direction or launcher setting
 * only has to be changed here.
 *
 * Usage:
 *     BioBuzzRobot robot = new BioBuzzRobot();
 *     robot.init(hardwareMap);
 *     robot.arcadeDrive(forward, rotate);
 *
 * The public static values below can be tuned live from FTC Dashboard (they are applied the
 * next time an OpMode is INITed for the PIDF values).
 */
@Config
public class BioBuzzRobot {

    /*
     * Launcher velocities, in encoder ticks per second. The motors we use in the FIRST Tech
     * Challenge have encoders with a resolution of 28 ticks per revolution, so RPM = value / 28 * 60.
     * TARGET is what we ask the launcher to spin at. MIN is the slowest speed at which a shot
     * will still be successful; we only feed elements into the launcher above this speed.
     */
    public static int LAUNCHER_TARGET_VELOCITY = 1175;
    public static int LAUNCHER_MIN_VELOCITY = 1150;

    public static double shooterP = 300.0;
    public static double shooterI = 0.0;
    public static double shooterD = 0.0;
    public static double shooterF = 12.5;

    private DcMotor leftDrive = null;
    private DcMotor rightDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo leftWindmillServo = null;
    private CRServo rightWindmillServo = null;

    private Servo ballBlockerServo = null;

    private CRServo topRollerServo = null;

    /*
     * Last powers sent to the drive motors, kept so OpModes can show them on telemetry.
     */
    private double leftPower;
    private double rightPower;

    public static double ballBlockerOpenPosition = 0.91;

    public static double ballBlockerClosePosition = 0.75;

    /*
     * Initialize the hardware variables. Note that the strings used here as parameters
     * to 'get' must correspond to the names assigned during the robot configuration step.
     */
    public void init(HardwareMap hardwareMap) {
        leftDrive = hardwareMap.get(DcMotor.class, "left_drive");
        rightDrive = hardwareMap.get(DcMotor.class, "right_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        rightWindmillServo = hardwareMap.get(CRServo.class, "right_windmill");
        leftWindmillServo = hardwareMap.get(CRServo.class, "left_windmill");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");
        ballBlockerServo = hardwareMap.get(Servo.class, "ball_blocker_servo");
        topRollerServo = hardwareMap.get(CRServo.class, "top_roller_servo");

        /*
         * To drive forward, most robots need the motor on one side to be reversed,
         * because the axles point in opposite directions. Pushing the left stick forward
         * MUST make robot go forward. So adjust these two lines based on your first test drive.
         * Note: The settings here assume direct drive on left and right wheels. Gear
         * Reduction or 90 Deg drives may require direction flips
         */
        leftDrive.setDirection(DcMotor.Direction.FORWARD);
        rightDrive.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);

        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain. As the robot stops much quicker.
         */
        leftDrive.setZeroPowerBehavior(BRAKE);
        rightDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);
        // launcher.setZeroPowerBehavior(BRAKE);

        /*
         * Here we set our launcher to the RUN_USING_ENCODER runmode.
         * If you notice that you have no control over the velocity of the motor, it just jumps
         * right to a number much higher than your set point, make sure that your encoders are plugged
         * into the port right beside the motor itself. And that the motors polarity is consistent
         * through any wiring.
         */
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(shooterP, shooterI, shooterD, shooterF));

        /*
         * set Feeders to an initial value to initialize the servo controller
         */
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        leftWindmillServo.setPower(0);
        rightWindmillServo.setPower(0);
        ballBlockerServo.setPosition(ballBlockerClosePosition);
        topRollerServo.setPower(0);


        /*
         * Much like our drivetrain motors, we set the right intake servo to reverse so that both
         * servos work to pull elements into the intake.
         */
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        leftWindmillServo.setDirection(DcMotorSimple.Direction.REVERSE);
        rightWindmillServo.setDirection(DcMotorSimple.Direction.FORWARD);
        topRollerServo.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    // =========================================================================================
    //  DRIVE
    // =========================================================================================

    /*
     * "Arcade" style drive: forward/back on one axis, rotation on the other.
     */
    public void arcadeDrive(double forward, double rotate) {
        setDrivePower(forward + rotate, forward - rotate);
    }

    public void setDrivePower(double left, double right) {
        leftPower = left;
        rightPower = right;
        leftDrive.setPower(left);
        rightDrive.setPower(right);
    }

    public void stopDrive() {
        setDrivePower(0, 0);
    }

    public double getLeftPower() {
        return leftPower;
    }

    public double getRightPower() {
        return rightPower;
    }

    /*
     * Zero the drive encoders and switch to closed-loop speed control. Used by autonomous.
     */
    public void resetDriveEncoders() {
        leftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public int getLeftPosition() {
        return leftDrive.getCurrentPosition();
    }

    public int getRightPosition() {
        return rightDrive.getCurrentPosition();
    }

    /*
     * Start each side driving to an absolute encoder target (RUN_TO_POSITION). Returns
     * immediately; poll isDriveBusy() and call finishDriveToPosition() when done.
     */
    public void startDriveToPosition(int leftTarget, int rightTarget, double speed) {
        leftDrive.setTargetPosition(leftTarget);
        rightDrive.setTargetPosition(rightTarget);
        leftDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        speed = Math.abs(speed);
        setDrivePower(speed, speed);
    }

    public boolean isDriveBusy() {
        return leftDrive.isBusy() || rightDrive.isBusy();
    }

    public void finishDriveToPosition() {
        stopDrive();
        leftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // =========================================================================================
    //  INTAKE
    // =========================================================================================

    /*
     * Runs the intake motor and both corner servos together. Positive pulls elements in.
     */
    public void setIntakePower(double power) {
        intake.setPower(power);
        leftIntakeServo.setPower(power);
        rightIntakeServo.setPower(power);
    }

    // =========================================================================================
    //  LAUNCHER
    // =========================================================================================

    public void spinUpLauncher() {
        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
    }

    public void stopLauncher() {
        launcher.setVelocity(0);
    }

    public double getLauncherVelocity() {
        return launcher.getVelocity();
    }

    /*
     * True when the launcher wheel is spinning fast enough to make a successful shot.
     */
    public boolean isLauncherAtSpeed() {
        return getLauncherVelocity() > LAUNCHER_MIN_VELOCITY;
    }

    /*
     * Runs both windmill servos, which feed elements into the launcher wheel.
     */
    public void setWindmillPower(double power) {
        leftWindmillServo.setPower(power);
        double reduced_power = power * 0.2;
        rightWindmillServo.setPower(reduced_power);
        topRollerServo.setPower(power);
    }

    public void openBallBlocker() {
        ballBlockerServo.setPosition(ballBlockerOpenPosition);
    }

    public void closeBallBlocker() {
        ballBlockerServo.setPosition(ballBlockerClosePosition);
    }

    // =========================================================================================

    public void stopAll() {
        stopDrive();
        setIntakePower(0);
        setWindmillPower(0);
        stopLauncher();
    }
}
