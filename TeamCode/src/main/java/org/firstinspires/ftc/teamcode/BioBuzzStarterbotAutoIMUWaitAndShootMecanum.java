package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Mecanum IMU autonomous for when the robot starts at the PARKING position.
 *
 * Everything (commands, IMU, tuning values) comes from BioBuzzStarterbotAutoIMUMecanum. This
 * class only picks which routine to run. Write the actual moves in runParkingStartAuto() inside
 * BioBuzzStarterbotAutoIMUMecanum.java.
 */
@Autonomous(name = "Mec BioBuzz IMU Auto - Wait and Shoot", group = "StarterBot",
        preselectTeleOp = "Mec BioBuzz StarterBot Teleop (Custom PID)")
public class BioBuzzStarterbotAutoIMUWaitAndShootMecanum extends BioBuzzStarterbotAutoIMUMecanum {

    @Override
    protected void runRoutine() {
        runWaitandShootAuto();
    }

    @Override
    protected String startPositionName() {
        return "WAIT AND SHOOT";
    }
}
