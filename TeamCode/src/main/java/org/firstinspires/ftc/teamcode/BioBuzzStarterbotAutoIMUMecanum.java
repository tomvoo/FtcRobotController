package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

/*
 * ============================================================================================
 *  BioBuzz StarterBot Autonomous  -  Mecanum IMU (gyro) version
 * ============================================================================================
 *
 *  MULTIPLE OPMODES, ONE FILE
 *  --------------------------
 *  The field is symmetric, so there is no red/blue choice. Instead each routine shows up as
 *  its own OpMode on the Driver Station:
 *
 *      "Mec BioBuzz IMU Auto - Shooting Start"             -> runs runShootingStartAuto()
 *      "Mec BioBuzz IMU Auto - Shooting Start 12 Pollen"   -> runs runShootingStart12pollen()
 *      "Mec BioBuzz IMU Auto - Solo Shooting Start"        -> runs runSoloShootingStart()
 *      "Mec BioBuzz IMU Auto - Parking Start"              -> runs runParkingStartAuto()
 *      "Mec BioBuzz IMU Auto - Parking Start 8 Pollen"     -> runs runParkingStart8pollen()
 *      "Mec BioBuzz IMU Auto - Wait and Shoot"             -> runs runWaitandShootAuto()
 *
 *  All routines live right below, so all auto editing happens in this one file.
 *  (The subclass files only tell the Driver Station which routine to run.)
 *
 *  Same commands as BioBuzzStarterbotAutoMecanum, but turns, straight drives, and strafes use
 *  the Control Hub's built-in IMU to control the robot's heading instead of trusting only the
 *  wheel encoders.
 *
 *  HOW HEADING WORKS IN THIS FILE
 *  ------------------------------
 *  When START is pressed the robot's heading is set to 0. Every turn changes a "target heading":
 *      turnLeft(90)   -> target goes up by 90   (counter-clockwise is positive)
 *      turnRight(90)  -> target goes down by 90
 *  Because turns add to the target (instead of "turn 90 from wherever I ended up"), small errors
 *  do NOT pile up over the routine. Straight drives and strafes also steer to hold the target
 *  heading, so if a wheel slips the robot corrects itself.
 *
 *  Available commands:
 *
 *      driveForward(inches);           // drive straight forward, holding heading
 *      driveBackward(inches);          // drive straight backward, holding heading
 *      strafeLeft(inches);             // slide left, holding heading
 *      strafeRight(inches);            // slide right, holding heading
 *      turnLeft(degrees);              // spin counter-clockwise (uses IMU)
 *      turnRight(degrees);             // spin clockwise (uses IMU)
 *      faceHeading(degrees);           // turn to face an exact heading (0 = start direction,
 *                                      //   90 = quarter-turn left of start, -90 = right of start)
 *      intake(seconds);                // run the intake (motor + corner servos)
 *      shoot(seconds);                 // spin up the launcher, then feed for this many seconds
 *      shootIfTagsDetected(seconds);   // check Limelight 3A for >= 2 tags (hive up); shoot if seen
 *      waitForTags(timeoutSeconds);    // wait up to timeout for >= 2 distinct AprilTags
 *      areTagsDetected();              // true when Limelight currently sees >= 2 distinct tags
 *      dropFlowerWedge();              // lower the flower wedge servo and wait briefly to settle
 *      raiseFlowerWedge();             // raise the flower wedge servo and wait briefly to settle
 *      spinUpLauncher();               // start the launcher early (e.g. while driving)
 *      stopLauncher();                 // turn the launcher off
 *      waitSeconds(seconds);           // do nothing for a bit
 *
 *  Optional speed: driveForward(10, 0.3), strafeLeft(12, 0.4), or turnLeft(90, 0.3) (0.0 to 1.0).
 *
 *  NOTE: degrees here are REAL degrees. If an encoder auto used numbers like 86 to make up for
 *  scrubbing, you probably want 90 here.
 *
 *  CHECK THE IMU FIRST
 *  -------------------
 *  After INIT, the Driver Station shows "Heading". Rotate the robot by hand counter-clockwise
 *  (to the left, seen from above): the number must go UP. If it goes down, or barely changes when
 *  you rotate, the hub orientation below (LOGO_DIRECTION / USB_DIRECTION) is wrong.
 *
 *  TUNING (values can be changed live in FTC Dashboard under BioBuzzStarterbotAutoIMUMecanum)
 *  --------------------------------------------------------------------------------------------
 *  - Robot stops short / creeps slowly at the end of a turn: raise TURN_MIN_POWER (0.12 - 0.20).
 *  - Robot wiggles back and forth around the target: lower TURN_GAIN or TURN_MIN_POWER.
 *  - Turn is slow overall: raise TURN_GAIN, or pass a higher speed to turnLeft/turnRight.
 *  - Robot weaves while driving straight: lower DRIVE_HEADING_GAIN.
 *  - Robot twists while strafing: adjust STRAFE_HEADING_GAIN.
 * ============================================================================================
 */

@Config
@Autonomous(name = "Mec BioBuzz IMU Auto - Shooting Start", group = "StarterBot",
        preselectTeleOp = "Mec BioBuzz StarterBot Teleop (Custom PID)")
public class  BioBuzzStarterbotAutoIMUMecanum extends LinearOpMode {

    // =========================================================================================
    //  AUTONOMOUS ROUTINES  -  The team edits these methods.
    // =========================================================================================

    /** Robot starts at the SHOOTING position. */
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

    /**
     * Solo autonomous starting at the SHOOTING position: shoots preloaded pollen, picks up the
     * near garden, crosses through the center to the far hive, shoots, picks up the far flower,
     * shoots again, and parks on the far side.
     *
     * <p>NOTE: Center-crossing distances below are drafted from the field geometry in the other
     * routines — verify and tune on the field before competition.
     */
    protected void runSoloShootingStart() {
        // Shoot preloaded pollen at near hive
        shoot(3);

        // Pickup Garden
        driveBackward(12);
        strafeRight(51);
        robot.setIntakePower(INTAKE_POWER);
        driveForward(18);
        driveBackward(18);
        robot.setIntakePower(0);

        // Go through center to the other side (DRAFT: verify distances on field)
        strafeLeft(19);
        turnRight(180);
        driveForward(72);
        strafeRight(32);
        driveForward(12);

        // Shoot other side (only if hive is up / >= 2 tags visible)
        shootIfTagsDetected(3);

        // Pickup far flower
        driveBackward(12);
        strafeLeft(12);
        robot.setIntakePower(INTAKE_POWER);
        dropFlowerWedge();
        driveForward(12);
        waitSeconds(0.5);
        driveBackward(8);
        raiseFlowerWedge();

        // Shoot again (only if hive is up / >= 2 tags visible)
        strafeLeft(12);
        turnLeft(45);
        shootIfTagsDetected(3);
        robot.setIntakePower(0);

        // Park on far side
        turnRight(45);
        strafeLeft(30);
    }

    protected void runParkingStart8pollen() {
        // Wait up to 6 seconds for >= 2 distinct AprilTags (hive up); skip first shot if timed out
        shootIfTagsDetected(3, 6.0);
        driveBackward(12);
        strafeLeft(12);
        robot.setIntakePower(INTAKE_POWER);
        dropFlowerWedge();
        driveForward(12);
        waitSeconds(0.5);
        driveBackward(8);
        raiseFlowerWedge();
        strafeLeft(12);
        turnLeft(45);
        shoot(3);
        turnRight(45);
        strafeLeft(30);
    }

    protected void runShootingStart12pollen() {
        shoot(3);

        // Pickup Garden
        driveBackward(12);
        strafeRight(51);
        robot.setIntakePower(INTAKE_POWER);
        driveForward(18);

        driveBackward(12);
        strafeLeft(51);
        driveForward(12);

        // Shoot only if >= 2 distinct AprilTags are detected (hive up)
        shootIfTagsDetected(3);
        robot.setIntakePower(0);

        // Drive to Flower
        driveBackward(12);
        strafeRight(32);
        driveBackward(24);
        turnRight(90);
        dropFlowerWedge();
        robot.setIntakePower(INTAKE_POWER);
        driveForward(12);
        waitSeconds(0.5);
        driveBackward(1);
        driveForward(1);

        // Go to Scoring position 2
        driveBackward(12);
        raiseFlowerWedge();
        turnLeft(90);
        driveForward(32);
        turnRight(45);
        // Shoot only if >= 2 distinct AprilTags are detected (hive up)
        shootIfTagsDetected(3);
        robot.setIntakePower(0);

        // Go Park!
        turnLeft(45);
        driveBackward(96);
        strafeRight(12);
    }

    /** Robot starts at the PARKING position. */
    protected void runParkingStartAuto() {
        driveBackward(12);
        turnLeft(90);
        driveForward(42);
    }

    protected void runWaitandShootAuto() {
        waitSeconds(10);
        shoot(5);
        driveBackward(12);
        turnLeft(90);
        driveForward(42);
    }

    /**
     * Which routine this OpMode runs. BioBuzzStarterbotAutoIMUParkingMecanum overrides this to
     * run runParkingStartAuto() instead. Students don't need to change this.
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

    // How the Control Hub is mounted on the robot. Verify after INIT by turning LEFT by hand.
    static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIRECTION =
            RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
    static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIRECTION =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

    // Turn control. Power = error (degrees) * TURN_GAIN, limited to the turn speed.
    public static double TURN_GAIN = 0.015;
    // Smallest power that still actually rotates the robot. Too low = stalls short of target.
    public static double TURN_MIN_POWER = 0.10;
    // The turn is "done" once the heading is within this many degrees...
    public static double TURN_TOLERANCE_DEG = 1.0;
    // ...and has stayed there for this long (lets the robot stop wobbling).
    public static double TURN_SETTLE_SEC = 0.15;

    // Steering while driving straight or strafing.
    public static double DRIVE_HEADING_GAIN = 0.03;
    public static double STRAFE_HEADING_GAIN = 0.03;

    // =========================================================================================
    //  LIMELIGHT 3A & FLOWER WEDGE SETTINGS
    // =========================================================================================

    static final String LIMELIGHT_NAME = "limelight";
    public static int LIMELIGHT_APRILTAG_PIPELINE = 0;
    /** Minimum number of distinct AprilTag IDs visible to consider the hive UP. */
    public static int MIN_TAGS_FOR_HIVE_UP = 2;
    /** Maximum age (ms) of a Limelight result before treating it as stale. */
    public static int LIMELIGHT_MAX_STALENESS_MS = 250;
    /** Brief poll window (seconds) used by shootIfTagsDetected() to avoid single-frame dropouts. */
    public static double TAG_CHECK_TIMEOUT_SEC = 0.5;
    /** Time (seconds) to let the flower wedge servo reach its target position before driving. */
    public static double FLOWER_WEDGE_SETTLE_SEC = 0.3;

    // =========================================================================================
    //  ROBOT SETTINGS  -  same mechanical constants as BioBuzzStarterbotAutoMecanum.
    // =========================================================================================

    static final double COUNTS_PER_MOTOR_REV = 537.7;
    static final double DRIVE_GEAR_REDUCTION = 1.0;
    static final double WHEEL_DIAMETER_INCHES = 104.0 / 25.4;   // 96 mm mecanum wheels

    public static double DRIVE_CORRECTION = 1.0;
    public static double STRAFE_CORRECTION = 1.1;

    static final double DEFAULT_DRIVE_SPEED = 0.75;
    static final double DEFAULT_STRAFE_SPEED = 0.75;
    static final double DEFAULT_TURN_SPEED = 0.6;

    static final double LAUNCHER_SPINUP_TIMEOUT_SEC = 3.0;
    static final double INTAKE_POWER = 1.0;
    static final double DRIVE_STARTUP_GRACE_SEC = 0.05;
    static final int TARGET_TOLERANCE_TICKS = 5;

    private double countsPerInch() {
        return (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) / (WHEEL_DIAMETER_INCHES * Math.PI)
                * DRIVE_CORRECTION;
    }

    private double strafeCountsPerInch() {
        return (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) / (WHEEL_DIAMETER_INCHES * Math.PI)
                * STRAFE_CORRECTION;
    }

    // =========================================================================================
    //  HARDWARE
    // =========================================================================================

    // Once custom shooter PID is tuned, swap to: new BioBuzzMecanumRobotPID()
    private final BioBuzzMecanumRobot robot = new BioBuzzMecanumRobotPID();
    private IMU imu;
    private Limelight3A limelight;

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

        try {
            while (opModeInInit()) {
                telemetry.addData("START POSITION", startPositionName());
                telemetry.addData("Heading", "%.1f deg  (turn robot LEFT by hand: should go UP)",
                        imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
                addLimelightTelemetry();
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
        } finally {
            stopEverything();
        }
    }

    private void initHardware() {
        robot.init(hardwareMap);
        robot.resetDriveEncoders();

        // "imu" is the default name of the Control Hub's built-in IMU in the robot configuration.
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO_DIRECTION, USB_DIRECTION)));
        imu.resetYaw();

        // Optional lookup so OpModes that don't use vision still run if the Limelight is unplugged.
        limelight = hardwareMap.tryGet(Limelight3A.class, LIMELIGHT_NAME);
        if (limelight != null) {
            limelight.pipelineSwitch(LIMELIGHT_APRILTAG_PIPELINE);
            limelight.start();
        }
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

    /** Strafe sideways to the right a number of inches, holding the current target heading. */
    public void strafeRight(double inches) {
        strafeRight(inches, DEFAULT_STRAFE_SPEED);
    }

    public void strafeRight(double inches, double speed) {
        currentStep = String.format("Strafe right %.1f in", inches);
        gyroStrafe(speed, inches);
    }

    /** Strafe sideways to the left a number of inches, holding the current target heading. */
    public void strafeLeft(double inches) {
        strafeLeft(inches, DEFAULT_STRAFE_SPEED);
    }

    public void strafeLeft(double inches, double speed) {
        currentStep = String.format("Strafe left %.1f in", inches);
        gyroStrafe(speed, -inches);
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
        robot.spinUpPollenLauncher();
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
        if (robot instanceof BioBuzzMecanumRobotPID) {
            ((BioBuzzMecanumRobotPID) robot).getFeederCadence().reset();
        }
        stepTimer.reset();
        while (opModeIsActive()
                && !robot.isPollenLauncherAtSpeed()
                && stepTimer.seconds() < LAUNCHER_SPINUP_TIMEOUT_SEC) {
            showStatus();
        }

        currentStep = String.format("Shooting %.1f s", seconds);
        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < seconds) {
            if (robot instanceof BioBuzzMecanumRobotPID) {
                BioBuzzMecanumRobotPID pidRobot = (BioBuzzMecanumRobotPID) robot;
                pidRobot.update();
                ShooterFeederCadence.State feedState =
                        pidRobot.updateFeeder(true, pidRobot.isPollenLauncherAtSpeed(), 0.0);
                telemetry.addData("Feed state", feedState.name());
                telemetry.addData("Blocker open", pidRobot.getFeederCadence().shouldOpenBlocker());
                telemetry.addData("Bang-bang", pidRobot.isBangBangActive());
                telemetry.addData("Settled", pidRobot.isLauncherSettled());
                showStatus(false);
            } else {
                if (robot.isPollenLauncherAtSpeed()) {
                    robot.openBallBlocker();
                    robot.setWindmillPower(1);
                    robot.setIntakePower(0.5);
                } else {
                    robot.closeBallBlocker();
                    robot.setWindmillPower(0);
                    robot.setIntakePower(ShooterFeederCadence.RECOVER_INTAKE_POWER);
                }
                showStatus();
            }
        }

        if (robot instanceof BioBuzzMecanumRobotPID) {
            ((BioBuzzMecanumRobotPID) robot).getFeederCadence().reset();
        }
        robot.closeBallBlocker();
        robot.setWindmillPower(0);
        robot.setIntakePower(0);
        stopLauncher();
    }

    /** Pause for a number of seconds. */
    public void waitSeconds(double seconds) {
        currentStep = String.format("Wait %.1f s", seconds);
        pauseFor(seconds);
    }

    /** Lower the flower wedge servo and wait briefly for it to reach the down position. */
    public void dropFlowerWedge() {
        currentStep = "Drop flower wedge";
        robot.setFlowerWedgeDownPosition();
        if (FLOWER_WEDGE_SETTLE_SEC > 0) {
            pauseFor(FLOWER_WEDGE_SETTLE_SEC);
        } else {
            showStatus();
        }
    }

    /** Raise the flower wedge servo and wait briefly for it to reach the up position. */
    public void raiseFlowerWedge() {
        currentStep = "Raise flower wedge";
        robot.setFlowerWedgeUpPosition();
        if (FLOWER_WEDGE_SETTLE_SEC > 0) {
            pauseFor(FLOWER_WEDGE_SETTLE_SEC);
        } else {
            showStatus();
        }
    }

    /** True when the Limelight 3A currently sees at least MIN_TAGS_FOR_HIVE_UP distinct AprilTags. */
    public boolean areTagsDetected() {
        return getDetectedTagIds(0L).size() >= MIN_TAGS_FOR_HIVE_UP;
    }

    /**
     * Wait up to {@code timeoutSeconds} for the Limelight 3A to see at least
     * {@link #MIN_TAGS_FOR_HIVE_UP} distinct AprilTags (hive up). Returns true immediately once
     * detected, or false if the timeout expires (or the Limelight is not configured).
     */
    public boolean waitForTags(double timeoutSeconds) {
        currentStep = String.format("Wait for >= %d tags (%.1f s max)",
                MIN_TAGS_FOR_HIVE_UP, timeoutSeconds);
        if (limelight == null) {
            showStatus();
            return false;
        }
        long minTimestampMs = timeoutSeconds > 0.0 ? System.currentTimeMillis() : 0L;
        stepTimer.reset();
        while (opModeIsActive()) {
            Set<Integer> tagIds = getDetectedTagIds(minTimestampMs);
            if (tagIds.size() >= MIN_TAGS_FOR_HIVE_UP) {
                telemetry.addData("Tags detected", "%d %s", tagIds.size(), tagIds);
                showStatus();
                return true;
            }
            if (stepTimer.seconds() >= timeoutSeconds) {
                break;
            }
            showStatus();
        }
        return false;
    }

    /**
     * Poll briefly (up to {@link #TAG_CHECK_TIMEOUT_SEC}) for at least
     * {@link #MIN_TAGS_FOR_HIVE_UP} distinct AprilTags; shoot only if detected.
     *
     * @return true if tags were detected and {@link #shoot(double)} ran, false if skipped
     */
    public boolean shootIfTagsDetected(double shootSeconds) {
        return shootIfTagsDetected(shootSeconds, TAG_CHECK_TIMEOUT_SEC);
    }

    /**
     * Wait up to {@code checkTimeoutSeconds} for at least {@link #MIN_TAGS_FOR_HIVE_UP} distinct
     * AprilTags; shoot immediately if detected, or skip shooting if the timeout expires.
     *
     * @return true if tags were detected and {@link #shoot(double)} ran, false if skipped
     */
    public boolean shootIfTagsDetected(double shootSeconds, double checkTimeoutSeconds) {
        if (waitForTags(checkTimeoutSeconds)) {
            shoot(shootSeconds);
            return true;
        }
        currentStep = String.format("Skipped shoot (< %d tags)", MIN_TAGS_FOR_HIVE_UP);
        showStatus();
        return false;
    }

    private void pauseFor(double seconds) {
        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < seconds) {
            showStatus();
        }
    }

    // =========================================================================================
    //  LIMELIGHT HELPERS
    // =========================================================================================

    /**
     * Returns the distinct AprilTag (fiducial) IDs in the latest fresh Limelight frame, or an
     * empty set if the Limelight is absent, has no valid result, or the frame is stale/old.
     */
    private Set<Integer> getDetectedTagIds(long minControlHubTimestampMs) {
        Set<Integer> tagIds = new HashSet<>();
        if (limelight == null) {
            return tagIds;
        }
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return tagIds;
        }
        if (result.getStaleness() > LIMELIGHT_MAX_STALENESS_MS) {
            return tagIds;
        }
        if (minControlHubTimestampMs > 0L
                && result.getControlHubTimeStamp() < minControlHubTimestampMs) {
            return tagIds;
        }
        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials != null) {
            for (LLResultTypes.FiducialResult fiducial : fiducials) {
                tagIds.add(fiducial.getFiducialId());
            }
        }
        return tagIds;
    }

    private void addLimelightTelemetry() {
        if (limelight == null) {
            telemetry.addData("Limelight", "NOT FOUND (%s)", LIMELIGHT_NAME);
            return;
        }
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            telemetry.addData("Limelight", "No data yet (connected=%b)", limelight.isConnected());
            return;
        }
        Set<Integer> tagIds = getDetectedTagIds(0L);
        boolean hiveUp = tagIds.size() >= MIN_TAGS_FOR_HIVE_UP;
        telemetry.addData("Limelight", "Tags: %d %s | Hive: %s (stale %d ms)",
                tagIds.size(), tagIds, hiveUp ? "UP" : "DOWN", result.getStaleness());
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
     * Drive straight forward/backward a set distance using the encoders (RUN_TO_POSITION),
     * while using the IMU to steer back onto targetHeading if the robot starts to drift.
     */
    private void gyroDrive(double speed, double inches) {
        if (!opModeIsActive()) return;

        speed = Math.abs(speed);
        int move = (int) Math.round(inches * countsPerInch());

        robot.clearBulkCache();
        int lfTarget = robot.getLeftFrontPosition() + move;
        int rfTarget = robot.getRightFrontPosition() + move;
        int lbTarget = robot.getLeftBackPosition() + move;
        int rbTarget = robot.getRightBackPosition() + move;

        robot.startDriveToPosition(lfTarget, rfTarget, lbTarget, rbTarget, speed);

        // Timeout: 2 seconds plus 1 second per 10 inches of travel.
        double timeoutSec = 2.0 + Math.abs(inches) / 10.0;
        boolean hasMove = Math.abs(move) > TARGET_TOLERANCE_TICKS;
        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < timeoutSec) {
            robot.clearBulkCache();
            boolean busy = robot.isDriveBusy();
            if (!busy && !(hasMove && stepTimer.seconds() < DRIVE_STARTUP_GRACE_SEC)) {
                break;
            }

            double error = targetHeading - getHeading();
            // Cap steering correction at half drive speed so no wheel stops or reverses.
            double steer = Range.clip(error * DRIVE_HEADING_GAIN, -speed / 2, speed / 2);

            // In RUN_TO_POSITION the motor picks its own direction and only uses power magnitude.
            if (inches < 0) steer = -steer;

            robot.setDrivePowers(speed - steer, speed + steer, speed - steer, speed + steer);

            telemetry.addData("LF/RF target / pos", "%d/%d  %d/%d",
                    lfTarget, robot.getLeftFrontPosition(),
                    rfTarget, robot.getRightFrontPosition());
            telemetry.addData("LB/RB target / pos", "%d/%d  %d/%d",
                    lbTarget, robot.getLeftBackPosition(),
                    rbTarget, robot.getRightBackPosition());
            telemetry.addData("Heading error", "%.1f", error);
            showStatus();
        }

        robot.finishDriveToPosition();
        sleep(100);
    }

    /**
     * Strafe sideways a set distance using the encoders (RUN_TO_POSITION), while using the IMU
     * to apply a front/back speed differential that keeps the robot pointed at targetHeading.
     * Positive inches = strafe right; negative inches = strafe left.
     */
    private void gyroStrafe(double speed, double inches) {
        if (!opModeIsActive()) return;

        speed = Math.abs(speed);
        int move = (int) Math.round(inches * strafeCountsPerInch());

        robot.clearBulkCache();
        int lfTarget = robot.getLeftFrontPosition() + move;
        int rfTarget = robot.getRightFrontPosition() - move;
        int lbTarget = robot.getLeftBackPosition() - move;
        int rbTarget = robot.getRightBackPosition() + move;

        robot.startDriveToPosition(lfTarget, rfTarget, lbTarget, rbTarget, speed);

        // Timeout: 2 seconds plus 1 second per 10 inches of travel.
        double timeoutSec = 2.0 + Math.abs(inches) / 10.0;
        boolean hasMove = Math.abs(move) > TARGET_TOLERANCE_TICKS;
        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < timeoutSec) {
            robot.clearBulkCache();
            boolean busy = robot.isDriveBusy();
            if (!busy && !(hasMove && stepTimer.seconds() < DRIVE_STARTUP_GRACE_SEC)) {
                break;
            }

            double error = targetHeading - getHeading();
            double steer = Range.clip(error * STRAFE_HEADING_GAIN, -speed / 2, speed / 2);

            if (inches < 0) steer = -steer;

            // Front vs. back differential adds pure yaw torque during strafing without forward drift.
            robot.setDrivePowers(speed - steer, speed - steer, speed + steer, speed + steer);

            telemetry.addData("LF/RF target / pos", "%d/%d  %d/%d",
                    lfTarget, robot.getLeftFrontPosition(),
                    rfTarget, robot.getRightFrontPosition());
            telemetry.addData("LB/RB target / pos", "%d/%d  %d/%d",
                    lbTarget, robot.getLeftBackPosition(),
                    rbTarget, robot.getRightBackPosition());
            telemetry.addData("Heading error", "%.1f", error);
            showStatus();
        }

        robot.finishDriveToPosition();
        sleep(100);
    }

    private void stopEverything() {
        robot.stopAll();
        if (limelight != null) {
            limelight.stop();
        }
    }

    private void showStatus() {
        showStatus(true);
    }

    private void showStatus(boolean updateRobot) {
        if (updateRobot) {
            robot.update();
        }
        telemetry.addData("Start position", startPositionName());
        telemetry.addData("Step", currentStep);
        telemetry.addData("Time", "%.1f s", runtime.seconds());
        telemetry.addData("Heading", "%.1f deg", totalHeading);
        telemetry.addData("Launcher velocity", "%.0f", robot.getLauncherVelocity());
        addLimelightTelemetry();
        telemetry.update();
    }
}
