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
 * All of the Mecanum BioBuzz StarterBot hardware in one place. BioBuzzStarterbotTeleopMecanum,
 * BioBuzzStarterbotTeleopMecanumPID, BioBuzzStarterbotAutoMecanum, and
 * BioBuzzStarterbotAutoIMUMecanum all share this class instead of talking to the motors and
 * servos directly.
 *
 * Usage:
 *     BioBuzzMecanumRobot robot = new BioBuzzMecanumRobot();
 *     robot.init(hardwareMap);
 *     robot.mecanumDrive(forward, strafe, rotate);
 *
 * The public static values below can be tuned live from FTC Dashboard (they are applied the
 * next time an OpMode is INITed for the PIDF values).
 */
@Config
public class BioBuzzMecanumRobot {

    /*
     * Launcher velocities, in encoder ticks per second (28 ticks/rev -> RPM = value / 28 * 60).
     * Shared across TeleOp and Autonomous Mecanum OpModes.
     */
    public static int LAUNCHER_TARGET_VELOCITY = 1260; // 2678 RPM
    public static int LAUNCHER_MIN_VELOCITY = 1200;    // 2571 RPM

    public static int POLLEN_TARGET_VELOCITY = 1250;
    public static int POLLEN_MIN_VELOCITY = 1225;

    public static double shooterP = 300.0;
    public static double shooterI = 0.0;
    public static double shooterD = 0.0;
    public static double shooterF = 12.5;

    /*
     * Ball blocker servo endpoints (live-tunable on FTC Dashboard under BioBuzzMecanumRobot).
     * To minimize servo travel time during rapid cadence modulation, test incrementing
     * ballBlockerOpenPosition upward toward ballBlockerClosePosition (e.g., 0.42..0.52) on the
     * robot while verifying Nectar balls still clear smoothly without jamming.
     */
    public static double ballBlockerOpenPosition = 0.5;
    public static double ballBlockerClosePosition = 0.71;

    public static double flowerWedgeUpPosition = 0.11;

    public static double flowerWedgeDownPosition = 0.54;

    private DcMotor leftFrontDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightBackDrive = null;
    protected DcMotorEx launcher = null;
    protected DcMotorEx launcher2 = null;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;
    private Servo ballBlocker = null;

    private Servo flowerWedge = null;

    /*
     * Last powers sent to the drive motors, kept so OpModes can show them on telemetry.
     */
    private double leftFrontPower;
    private double rightFrontPower;
    private double leftBackPower;
    private double rightBackPower;

    /*
     * Initialize the hardware variables. The names passed to hardwareMap.get() match
     * BioBuzzStarterbotTeleopMecanum.
     */
    public void init(HardwareMap hardwareMap) {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher2 = hardwareMap.get(DcMotorEx.class, "launcher2");
        windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");
        ballBlocker = hardwareMap.get(Servo.class, "ball_blocker");
        flowerWedge = hardwareMap.get(Servo.class, "flower_wedge");


        /*
         * Mecanum drive motor directions (matching BioBuzzStarterbotTeleopMecanum).
         */
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);

        /*
         * BRAKE mode stops the drivetrain and intake quickly when power goes to 0.
         */
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        /*
         * Closed-loop velocity control for the launcher flywheel.
         */
        initLauncher(hardwareMap);

        /*
         * Initialize servos to safe starting states.
         */
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);
        ballBlocker.setPosition(ballBlockerClosePosition);
        flowerWedge.setPosition(flowerWedgeUpPosition);

        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    /**
     * Configures the launcher motor mode and closed-loop controller. Subclasses such as
     * {@link BioBuzzMecanumRobotPID} override this to run custom software PID instead of the
     * motor's built-in {@code RUN_USING_ENCODER} loop.
     */
    protected void initLauncher(HardwareMap hardwareMap) {
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(shooterP, shooterI, shooterD, shooterF));
    }

    // =========================================================================================
    //  DRIVE
    // =========================================================================================

    /*
     * Mecanum drive mixing: positive forward moves ahead, positive strafe slides right,
     * positive rotate turns clockwise.
     */
    public void mecanumDrive(double forward, double strafe, double rotate) {
        double lf = forward + strafe + rotate;
        double rf = forward - strafe - rotate;
        double lb = forward - strafe + rotate;
        double rb = forward + strafe - rotate;

        double max = Math.max(Math.abs(lf), Math.abs(rf));
        max = Math.max(max, Math.abs(lb));
        max = Math.max(max, Math.abs(rb));

        if (max > 1.0) {
            lf /= max;
            rf /= max;
            lb /= max;
            rb /= max;
        }

        setDrivePowers(lf, rf, lb, rb);
    }

    public void setDrivePowers(double lf, double rf, double lb, double rb) {
        leftFrontPower = lf;
        rightFrontPower = rf;
        leftBackPower = lb;
        rightBackPower = rb;
        leftFrontDrive.setPower(lf);
        rightFrontDrive.setPower(rf);
        leftBackDrive.setPower(lb);
        rightBackDrive.setPower(rb);
    }

    public void setDrivePower(double left, double right) {
        setDrivePowers(left, right, left, right);
    }

    public void stopDrive() {
        setDrivePowers(0, 0, 0, 0);
    }

    public double getLeftFrontPower() {
        return leftFrontPower;
    }

    public double getRightFrontPower() {
        return rightFrontPower;
    }

    public double getLeftBackPower() {
        return leftBackPower;
    }

    public double getRightBackPower() {
        return rightBackPower;
    }

    /*
     * Zero the drive encoders and switch to closed-loop speed control. Used by autonomous.
     */
    public void resetDriveEncoders() {
        leftFrontDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftFrontDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        clearBulkCache();
    }

    public int getLeftFrontPosition() {
        return leftFrontDrive.getCurrentPosition();
    }

    public int getRightFrontPosition() {
        return rightFrontDrive.getCurrentPosition();
    }

    public int getLeftBackPosition() {
        return leftBackDrive.getCurrentPosition();
    }

    public int getRightBackPosition() {
        return rightBackDrive.getCurrentPosition();
    }

    /*
     * Start all four drive wheels moving to absolute encoder targets (RUN_TO_POSITION).
     * Returns immediately; poll isDriveBusy() and call finishDriveToPosition() when done.
     */
    public void startDriveToPosition(int lfTarget, int rfTarget, int lbTarget, int rbTarget, double speed) {
        leftFrontDrive.setTargetPosition(lfTarget);
        rightFrontDrive.setTargetPosition(rfTarget);
        leftBackDrive.setTargetPosition(lbTarget);
        rightBackDrive.setTargetPosition(rbTarget);

        leftFrontDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightBackDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        double s = Math.abs(speed);
        setDrivePowers(s, s, s, s);

        // Write commands do not invalidate LynxModule bulk caches; clear so the first isDriveBusy()
        // check reads fresh motor status after the new target positions are latched.
        clearBulkCache();
    }

    public boolean isDriveBusy() {
        return leftFrontDrive.isBusy()
                && rightFrontDrive.isBusy()
                && leftBackDrive.isBusy()
                && rightBackDrive.isBusy();
    }

    public void finishDriveToPosition() {
        stopDrive();
        leftFrontDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        clearBulkCache();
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

    public void spinUpPollenLauncher() {
        launcher.setVelocity(POLLEN_TARGET_VELOCITY);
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

    public boolean isPollenLauncherAtSpeed() {
        return getLauncherVelocity() > POLLEN_MIN_VELOCITY;
    }

    /*
     * Runs the windmill feeder servo, which feeds elements into the launcher wheel.
     */
    public void setWindmillPower(double power) {
        windmillServo.setPower(power);
    }

    public void openBallBlocker() {
        ballBlocker.setPosition(ballBlockerOpenPosition);
    }

    public void closeBallBlocker() {
        ballBlocker.setPosition(ballBlockerClosePosition);
    }

    public void setFlowerWedgeUpPosition() {
        flowerWedge.setPosition(flowerWedgeUpPosition);
    }

    public void setFlowerWedgeDownPosition() {
        flowerWedge.setPosition(flowerWedgeDownPosition);
    }

    /**
     * Clears any cached hub bulk-read data. Overridden by subclasses (such as
     * {@link BioBuzzMecanumRobotPID}) that enable {@code LynxModule} bulk caching.
     */
    public void clearBulkCache() {
    }

    /**
     * Periodic control-loop hook called once per OpMode cycle. Subclasses running software
     * controllers (such as {@link BioBuzzMecanumRobotPID}) override this to update outputs.
     */
    public void update() {
    }

    // =========================================================================================

    public void stopAll() {
        stopDrive();
        setIntakePower(0);
        setWindmillPower(0);
        closeBallBlocker();
        stopLauncher();
    }
}
