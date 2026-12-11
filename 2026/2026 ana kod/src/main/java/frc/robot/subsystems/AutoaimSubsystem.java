package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;

public class AutoaimSubsystem extends SubsystemBase {

    private static final String LIMELIGHT_NAME = "limelight";

    // Dönüş (rotation) PID'si
    private final PIDController rotPid = new PIDController(0.025, 0.0, 0.002);

    public AutoaimSubsystem() {
        rotPid.setSetpoint(0.0);
        rotPid.setTolerance(1.0);
    }

    public double getRotationOutput() {
        if (!LimelightHelpers.getTV(LIMELIGHT_NAME)) {
            rotPid.reset(); // Hedef kaybolduğunda eski türev/integral hatasını temizler
            return 0.0;
        }

        double tx = LimelightHelpers.getTX(LIMELIGHT_NAME);

        // Robot ters dönüyorsa tx yerine -tx kullanın
        double output = rotPid.calculate(tx);
        return MathUtil.clamp(output, -0.4, 0.4);
    }

    public boolean isLocked() {
        // Hedef yoksa ve tx=0 varsayılıyorsa yanlış pozitif dönmesini engeller
        return LimelightHelpers.getTV(LIMELIGHT_NAME) && rotPid.atSetpoint();
    }
}
