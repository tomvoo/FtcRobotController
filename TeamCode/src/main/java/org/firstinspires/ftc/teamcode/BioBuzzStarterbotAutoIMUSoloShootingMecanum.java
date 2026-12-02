package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Mecanum IMU autonomous for the solo routine starting at the SHOOTING position.
 *
 * Everything (commands, IMU, Limelight 3A, tuning values) comes from
 * BioBuzzStarterbotAutoIMUMecanum. This class only picks which routine to run.
 * Edit the actual moves in runSoloShootingStart() inside BioBuzzStarterbotAutoIMUMecanum.java.
 */
@Autonomous(name = "Mec BioBuzz IMU Auto - Solo Shooting Start", group = "StarterBot",
        preselectTeleOp = "Mec BioBuzz StarterBot Teleop (Custom PID)")
public class BioBuzzStarterbotAutoIMUSoloShootingMecanum extends BioBuzzStarterbotAutoIMUMecanum {

    @Override
    protected void runRoutine() {
        runSoloShootingStart();
    }

    @Override
    protected String startPositionName() {
        return "SOLO SHOOTING";
    }
}
