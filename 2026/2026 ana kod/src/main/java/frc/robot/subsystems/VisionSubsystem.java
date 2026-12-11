package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.LimelightHelpers;

/**
 * Limelight kamera verilerini ve MegaTag2 konum tahminini yöneten alt sistem.
 * Bu sınıf sadece "Veri Sağlayıcı" (Data Provider) olarak görev yapar.
 */
public class VisionSubsystem extends SubsystemBase {

    private static final String LIMELIGHT_NAME = "limelight";

    public static final int PIPELINE_DEFAULT   = 0;
    public static final int PIPELINE_TARGETING = 10; // Belirli AprilTag ID'leri için yapılandırıldı

    private DriveSubsystem m_drive;

    // Simülasyon için üretilen sahte değerler
    private double m_simTX = 0.0;
    private boolean m_simHasTarget = false;

    public VisionSubsystem() {
        setTargetingPipeline(false);
        SmartDashboard.putBoolean("Limelight/HasTarget", false);
    }

    public void setTargetingPipeline(boolean targeting) {
        LimelightHelpers.setPipelineIndex(LIMELIGHT_NAME, targeting ? PIPELINE_TARGETING : PIPELINE_DEFAULT);
    }

    /**
     * DriveSubsystem referansını ayarlar.
     * RobotContainer constructor'da çağırılmalıdır.
     */
    public void setDriveSubsystem(DriveSubsystem drive) {
        this.m_drive = drive;
    }

    @Override
    public void periodic() {
        // Simülasyonda Limelight yerine hesaplanan değerleri kullan
        if (RobotBase.isSimulation()) {
            updateSimulation();
            return;
        }

        boolean hasTarget = LimelightHelpers.getTV(LIMELIGHT_NAME);
        SmartDashboard.putBoolean("Limelight/HasTarget", hasTarget);

        if (m_drive != null) {
            // MegaTag2 için robotun anlık jiroskop açısını ve dönüş hızını Limelight'a gönder
            double robotYawDeg = m_drive.getPose().getRotation().getDegrees();
            double yawRateDegPerSec = m_drive.getTurnRate();

            LimelightHelpers.SetRobotOrientation(
                LIMELIGHT_NAME,
                robotYawDeg,
                yawRateDegPerSec,
                0.0, 0.0, 0.0, 0.0
            );

            // MegaTag2 Blue Origin konum tahmini (LimelightHelpers 2026 standart API)
            LimelightHelpers.PoseEstimate mt2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(LIMELIGHT_NAME);

            if (mt2 != null && mt2.tagCount > 0) {
                // Robot çok hızlı dönerken (720 deg/s üzeri) veya (0,0) hatalı okumasında veriyi yoksay
                boolean isSpinningTooFast = Math.abs(yawRateDegPerSec) > 720.0;
                boolean isValidPose = mt2.pose.getX() != 0.0 || mt2.pose.getY() != 0.0;

                if (!isSpinningTooFast && isValidPose) {
                    // MegaTag2 kendi jiroskop açımıza güvendiği için dönüş standart sapmasını yüksek (9999999) veriyoruz
                    m_drive.addVisionMeasurement(
                        mt2.pose,
                        mt2.timestampSeconds,
                        VecBuilder.fill(0.5, 0.5, 9999999.0)
                    );
                }
            }
        }

        double distance = getDistanceMeters();
        SmartDashboard.putNumber("Limelight/TX", getTX());
        SmartDashboard.putNumber("Limelight/TY", getTY());
        SmartDashboard.putBoolean("Limelight/TargetFound", hasTarget());
        SmartDashboard.putNumber("Limelight/DistanceMeters", distance);
        SmartDashboard.putNumber("Mesafe (m)", distance);
    }

    /**
     * Simülasyonda, robotun konumundan hedefe olan açı farkını hesaplar.
     */
    private void updateSimulation() {
        if (m_drive == null) return;

        Pose2d robotPose = m_drive.getPose();
        Translation2d robotPos  = robotPose.getTranslation();
        Translation2d targetPos = FieldConstants.kHubLocation;

        // Hedefe olan mutlak saha içi açı
        Rotation2d fieldAngleToTarget = targetPos.minus(robotPos).getAngle();

        // Limelight Standardı: Hedef sağdaysa TX pozitiftir.
        double robotHeadingDeg = robotPose.getRotation().getDegrees();
        double targetDeg       = fieldAngleToTarget.getDegrees();
        double rawTX           = MathUtil.inputModulus(robotHeadingDeg - targetDeg, -180.0, 180.0);

        // Kameranın görüş alanı +/- 45 derece
        m_simHasTarget = Math.abs(rawTX) < 45.0;
        m_simTX        = m_simHasTarget ? rawTX : 0.0;

        double simDistance = robotPos.getDistance(targetPos);
        SmartDashboard.putBoolean("Limelight/HasTarget",    m_simHasTarget);
        SmartDashboard.putNumber("Limelight/TX",             m_simTX);
        SmartDashboard.putNumber("Limelight/Sim_TargetDeg",  targetDeg);
        SmartDashboard.putNumber("Limelight/Sim_RobotDeg",   robotHeadingDeg);
        SmartDashboard.putNumber("Limelight/DistanceMeters", simDistance);
        SmartDashboard.putNumber("Mesafe (m)",               simDistance);
    }

    // ── Limelight Ham Veri Metotları ──────────────────────────────────────────
    public double  getTX()     { return RobotBase.isSimulation() ? m_simTX : LimelightHelpers.getTX(LIMELIGHT_NAME); }
    public double  getTA()     { return RobotBase.isSimulation() ? 1.0     : LimelightHelpers.getTA(LIMELIGHT_NAME); }
    public double  getTY()     { return RobotBase.isSimulation() ? 0.0     : LimelightHelpers.getTY(LIMELIGHT_NAME); }
    public boolean hasTarget() { return RobotBase.isSimulation() ? m_simHasTarget : LimelightHelpers.getTV(LIMELIGHT_NAME); }

    /**
     * Algılanan hedefe olan mesafeyi metre cinsinden hesaplar.
     */
    public double getDistanceMeters() {
        if (!hasTarget()) return 0.0;
        if (RobotBase.isSimulation() && m_drive != null) {
            return m_drive.getPose().getTranslation().getDistance(FieldConstants.kHubLocation);
        }

        double ty = getTY();
        double angleToGoalRadians = Math.toRadians(VisionConstants.kCameraMountAngleDeg + ty);

        // 0'a bölünme hatasını engelle
        if (Math.abs(Math.tan(angleToGoalRadians)) < 1e-5) {
            return 0.0;
        }

        return (VisionConstants.kTargetHeightMeters - VisionConstants.kCameraHeightMeters)
               / Math.tan(angleToGoalRadians);
    }
}
