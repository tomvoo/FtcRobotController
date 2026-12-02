package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Mecanum IMU autonomous for the 8-pollen routine starting at the PARKING position.
 *
 * Everything (commands, IMU, Limelight 3A, tuning values) comes from
 * BioBuzzStarterbotAutoIMUMecanum. This class only picks which routine to run.
 * Edit the actual moves in runParkingStart8pollen() inside BioBuzzStarterbotAutoIMUMecanum.java.
 */
@Autonomous(name = "Mec BioBuzz IMU Auto - Parking Start 8 Pollen", group = "StarterBot",
        preselectTeleOp = "Mec BioBuzz StarterBot Teleop (Custom PID)")
public class BioBuzzStarterbotAutoIMUParking8PollenMecanum extends BioBuzzStarterbotAutoIMUMecanum {

    @Override
    protected void runRoutine() {
        runParkingStart8pollen();
    }

    @Override
    protected String startPositionName() {
        return "PARKING (8 POLLEN)";
    }
}
