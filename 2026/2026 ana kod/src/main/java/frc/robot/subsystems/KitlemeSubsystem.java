package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.KitlemeConstants;
import frc.robot.LimelightHelpers;

public class KitlemeSubsystem extends SubsystemBase {

    private static final String LIMELIGHT_NAME = "limelight";

    private final PIDController strafePid = new PIDController(
        KitlemeConstants.kStrafeP,
        KitlemeConstants.kStrafeI,
        KitlemeConstants.kStrafeD
    );

    private final PIDController rotationPid = new PIDController(
        KitlemeConstants.kRotationP,
        KitlemeConstants.kRotationI,
        KitlemeConstants.kRotationD
    );

    public KitlemeSubsystem() {
        strafePid.setSetpoint(0.0);
        strafePid.setTolerance(KitlemeConstants.kToleranceDegrees);

        rotationPid.setSetpoint(0.0);
        rotationPid.setTolerance(KitlemeConstants.kToleranceDegrees);
    }

    public double getStrafeOutput() {
        if (!LimelightHelpers.getTV(LIMELIGHT_NAME)) {
            strafePid.reset(); // Hedef kaybolduğunda eski türev/integral hatasını temizler
            return 0.0;
        }

        double tx = LimelightHelpers.getTX(LIMELIGHT_NAME);
        double output = strafePid.calculate(-tx);

        return MathUtil.clamp(output, -KitlemeConstants.kMaxOutput, KitlemeConstants.kMaxOutput);
    }

    public double getRotationOutput() {
        if (!LimelightHelpers.getTV(LIMELIGHT_NAME)) {
            rotationPid.reset(); // Hedef kaybolduğunda eski türev/integral hatasını temizler
            return 0.0;
        }

        double tx = LimelightHelpers.getTX(LIMELIGHT_NAME);
        double output = rotationPid.calculate(-tx);

        return MathUtil.clamp(output, -KitlemeConstants.kMaxOutput, KitlemeConstants.kMaxOutput);
    }

    public boolean isAligned() {
        // Hedef görünmüyorsa false döner, yanlış kilitlenme sinyali üretmez
        return LimelightHelpers.getTV(LIMELIGHT_NAME)
            && strafePid.atSetpoint()
            && rotationPid.atSetpoint();
    }

    /** PID kontrolcülerini manuel olarak sıfırlar. */
    public void resetControllers() {
        strafePid.reset();
        rotationPid.reset();
    }
}
