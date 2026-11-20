package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Mecanum IMU autonomous for when the robot starts at the PARKING position.
 *
 * Everything (commands, IMU, tuning values) comes from BioBuzzStarterbotAutoIMUMecanum. This
 * class only picks which routine to run. Write the actual moves in runParkingStartAuto() inside
 * BioBuzzStarterbotAutoIMUMecanum.java.
 */
@Autonomous(name = "Mec BioBuzz IMU Auto - Parking Start", group = "StarterBot",
        preselectTeleOp = "Mec BioBuzz StarterBot Teleop (Custom PID)")
public class BioBuzzStarterbotAutoIMUParkingMecanum extends BioBuzzStarterbotAutoIMUMecanum {

    @Override
    protected void runRoutine() {
        runParkingStartAuto();
    }

    @Override
    protected String startPositionName() {
        return "PARKING";
    }
}
