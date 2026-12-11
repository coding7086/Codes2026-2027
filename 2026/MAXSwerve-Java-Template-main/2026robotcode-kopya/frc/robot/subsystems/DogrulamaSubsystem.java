package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;

public class DogrulamaSubsystem extends SubsystemBase {

    private static final String LIMELIGHT_NAME = "limelight";

    //duzeltme degerleri
    private static final double kP = 0.03; //sagsol duzeltme katsayısı
    private static final double MAX_OUTPUT = 0.5;

    public DogrulamaSubsystem() {}

    // apriltage gore x duzeltme
    public double getXCorrection() {
        if (!LimelightHelpers.getTV(LIMELIGHT_NAME)) {
            return 0.0;
        }

        double tx = LimelightHelpers.getTX(LIMELIGHT_NAME);
        double output = -tx * kP;

        if (output > MAX_OUTPUT) output = MAX_OUTPUT;
        if (output < -MAX_OUTPUT) output = -MAX_OUTPUT;

        return output;
    }
    
}
