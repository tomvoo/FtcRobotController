package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/*
 * IMU autonomous for when the robot starts at the PARKING position.
 *
 * Everything (commands, IMU, tuning values) comes from BioBuzzStarterbotAutoIMU. This class only
 * picks which routine to run. Write the actual moves in runParkingStartAuto() inside
 * BioBuzzStarterbotAutoIMU.java.
 */
@Autonomous(name = "BioBuzz IMU Auto - Parking Start", group = "StarterBot",
        preselectTeleOp = "BioBuzz StarterBot Teleop")
@Disabled
public class BioBuzzStarterbotAutoIMUParking extends BioBuzzStarterbotAutoIMU {

    @Override
    protected void runRoutine() {
        runParkingStartAuto();
    }

    @Override
    protected String startPositionName() {
        return "PARKING";
    }
}
