package frc.robot.subsystems;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;
import frc.robot.Constants.VisionConstants;

/**
 * Limelight ile görseldeki hedef yapısını algılar ve mesafe hesaplar.
 * distance = (targetH - cameraH) / tan(cameraAngle + ty)
 */
public class VisionSubsystem extends SubsystemBase {

    public VisionSubsystem() {
        // Robot başladığında Hedef Algılama pipeline'ına geç
        setPipeline(VisionConstants.kTargetPipeline);
    }

    /** Limelight bir hedef (şekil) görüyor mu? */
    public boolean hasTarget() {
        return LimelightHelpers.getTV(VisionConstants.kLimelightName);
    }

    /** Pipeline değiştirir (0 = AprilTag, 1 = Nesne Algılama vb.) */
    public void setPipeline(int pipelineIndex) {
        LimelightHelpers.setPipelineIndex(VisionConstants.kLimelightName, pipelineIndex);
    }

    /**
     * Limelight'ın dikey açısından (ty) hedefe olan mesafeyi hesaplar.
     * @return Mesafe (metre). Hedef görünmüyorsa -1.0 döndürür.
     */
    public double getDistanceMeters() {
        if (!hasTarget()) return -1.0;

        double ty = LimelightHelpers.getTY(VisionConstants.kLimelightName);
        double angleRadians = Units.degreesToRadians(
                VisionConstants.kCameraMountAngleDegrees + ty);

        if (Math.tan(angleRadians) <= 0) return -1.0;

        return (VisionConstants.kTargetHeightMeters - VisionConstants.kCameraHeightMeters)
                / Math.tan(angleRadians);
    }

    @Override
    public void periodic() {
        double mesafe = getDistanceMeters();
        SmartDashboard.putBoolean("Limelight/Hedef Var mi?", hasTarget());
        SmartDashboard.putNumber("Limelight/Mesafe (Metre)", mesafe);
    }
}
