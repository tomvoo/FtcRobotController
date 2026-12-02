package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Mecanum IMU autonomous for the 12-pollen routine starting at the SHOOTING position.
 *
 * Everything (commands, IMU, Limelight 3A, tuning values) comes from
 * BioBuzzStarterbotAutoIMUMecanum. This class only picks which routine to run.
 * Edit the actual moves in runShootingStart12pollen() inside BioBuzzStarterbotAutoIMUMecanum.java.
 */
@Autonomous(name = "Mec BioBuzz IMU Auto - Shooting Start 12 Pollen", group = "StarterBot",
        preselectTeleOp = "Mec BioBuzz StarterBot Teleop (Custom PID)")
public class BioBuzzStarterbotAutoIMUShooting12PollenMecanum extends BioBuzzStarterbotAutoIMUMecanum {

    @Override
    protected void runRoutine() {
        runShootingStart12pollen();
    }

    @Override
    protected String startPositionName() {
        return "SHOOTING (12 POLLEN)";
    }
}
