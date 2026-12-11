package frc.robot.subsystems;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;

public class AutoaimSubsystem extends SubsystemBase {

    private static final String LIMELIGHT_NAME = "limelight" ;

    //rotation pid
    private final PIDController rotPid = new PIDController(0.015, 0.0, 0.002);

    public AutoaimSubsystem() {
        rotPid.setSetpoint(0.0);
        rotPid.setTolerance(1.0);
    }

    public double rotationdegerialma() {
        if (!LimelightHelpers.getTV(LIMELIGHT_NAME)) {
            return 0.0; //hedef yoksa dönmicek
        }

        double tx = LimelightHelpers.getTX(LIMELIGHT_NAME);

        //robot ters dönüyosa -tx yap
        return rotPid.calculate(tx);
    }
    public boolean kitlendi() {
        return rotPid.atSetpoint();
    }

    
}
