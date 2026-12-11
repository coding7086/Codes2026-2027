package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.VisionConstants;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.math.VecBuilder;

/**
 * Limelight kamera verilerini ve MegaTag2 konum tahminini yöneten alt sistem.
 * Bu sınıf sadece "Veri Sağlayıcı" (Data Provider) olarak görev yapar.
 * Mantıksal kararlar (nişan alma vb.) AimingSubsystem içindedir.
 */
public class VisionSubsystem extends SubsystemBase {

    private static final String LIMELIGHT_NAME = "limelight";

    public static final int PIPELINE_DEFAULT  = 0;
    public static final int PIPELINE_TARGETING = 10; // Belirli AprilTag ID'leri için yapılandırıldı

    

    private DriveSubsystem m_drive;

    // Simülasyon için üretilen sahte değerler
    private double m_simTX     = 0.0;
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

        if (hasTarget && m_drive != null) {
            // ── Odometre Güncellemesi (Botpose) ──
            // Mevcut LimelightHelpers versiyonunda botpose_wpiblue array döndürür: [x, y, z, roll, pitch, yaw, latency...]
            double[] botpose = LimelightHelpers.getBotpose_wpiBlue(LIMELIGHT_NAME);

            if (botpose != null && botpose.length >= 6) {
                // Robotun sahadaki tahmini konumu
                Pose2d visionPose = new Pose2d(botpose[0], botpose[1], Rotation2d.fromDegrees(botpose[5]));
                
                // Gecikmeyi hesapla (latency = capture latency + pipeline latency)
                // botpose[6] genellikle ms cinsinden latency'dir
                double timestamp = Timer.getFPGATimestamp() - (botpose[6] / 1000.0);

                // Odometreyi güncelle
                m_drive.addVisionMeasurement(visionPose, timestamp, 
                                           edu.wpi.first.math.VecBuilder.fill(0.3, 0.3, 0.3));
            }
        }

        SmartDashboard.putNumber("Limelight/TX", getTX());
        SmartDashboard.putNumber("Limelight/TY", getTY()); 
        SmartDashboard.putBoolean("Limelight/TargetFound", hasTarget());
        SmartDashboard.putNumber("Limelight/DistanceMeters", getDistanceMeters());
        SmartDashboard.putNumber("Mesafe (m)", getDistanceMeters()); 
    }

    /**
     * Simülasyonda, robotun konumundan Speaker'a (hedefe) olan açı farkını hesaplar.
     * Bu, TX tabanlı nişan almanın simülasyonda da çalışmasına olanak tanır.
     */
    private void updateSimulation() {
        if (m_drive == null) return;

        Pose2d robotPose = m_drive.getPose();
        Translation2d robotPos  = robotPose.getTranslation();
        Translation2d targetPos = FieldConstants.kHubLocation;

        // Hedefe olan mutlak saha içi açı
        Rotation2d fieldAngleToTarget = targetPos.minus(robotPos).getAngle();

        // Limelight Standardı: Hedef sağdaysa TX pozitiftir.
        // TX = (Robot Yönü) - (Hedef Açısı)
        double robotHeadingDeg = robotPose.getRotation().getDegrees();
        double targetDeg       = fieldAngleToTarget.getDegrees();
        double rawTX           = robotHeadingDeg - targetDeg;

        // -180..180 normalize
        if (rawTX >  180) rawTX -= 360;
        if (rawTX < -180) rawTX += 360;

        // Kameranın görüş alanı +/- 45 derece (Geniş açılı Limelight)
        m_simHasTarget = Math.abs(rawTX) < 45.0;
        m_simTX        = m_simHasTarget ? rawTX : 0.0;

        SmartDashboard.putBoolean("Limelight/HasTarget",      m_simHasTarget);
        SmartDashboard.putNumber("Limelight/TX",               m_simTX);
        SmartDashboard.putNumber("Limelight/Sim_TargetDeg",   targetDeg);
        SmartDashboard.putNumber("Limelight/Sim_RobotDeg",    robotHeadingDeg);
        SmartDashboard.putNumber("Limelight/DistanceMeters",   robotPos.getDistance(targetPos));
    }

    // ── Limelight Ham Veri Metotları (simülasyonda simülasyon değerlerini döndürür) ──────
    public double  getTX()     { return RobotBase.isSimulation() ? m_simTX : LimelightHelpers.getTX(LIMELIGHT_NAME); }
    public double  getTA()     { return RobotBase.isSimulation() ? 1.0     : LimelightHelpers.getTA(LIMELIGHT_NAME); }
    public double  getTY()     { return RobotBase.isSimulation() ? 0.0     : LimelightHelpers.getTY(LIMELIGHT_NAME); }
    public boolean hasTarget() { return RobotBase.isSimulation() ? m_simHasTarget : LimelightHelpers.getTV(LIMELIGHT_NAME); }

    /**
     * Algılanan nesneye (Hub) olan mesafeyi metre cinsinden hesaplar.
     * kTargetHeightMeters = Hub hedef merkezinin yerden yüksekliği.
     */
    public double getDistanceMeters() {
        if (!hasTarget()) return 0.0;
        double ty = getTY();
        double angleToGoalRadians = Math.toRadians(VisionConstants.kCameraMountAngleDeg + ty);
        return (VisionConstants.kTargetHeightMeters - VisionConstants.kCameraHeightMeters)
               / Math.tan(angleToGoalRadians);
    }
}
