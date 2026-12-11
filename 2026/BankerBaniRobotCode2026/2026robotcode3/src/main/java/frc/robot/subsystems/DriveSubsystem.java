// Copyright (c) FIRST and Diğer WPILib katkıda bulunanlar.
// Açık Kaynak Yazılım; bu yazılımı WPILib BSD lisansı şartlarına göre
// değiştirebilir ve/veya paylaşabilirsiniz.

package frc.robot.subsystems;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.ADXRS450_Gyro;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.robot.Constants.DriveConstants;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class DriveSubsystem extends SubsystemBase {
  // MAXSwerve Modüllerini oluştur
  private final MAXSwerveModule m_frontLeft = new MAXSwerveModule(
      DriveConstants.kFrontLeftDrivingCanId,
      DriveConstants.kFrontLeftTurningCanId,
      DriveConstants.kFrontLeftChassisAngularOffset);

  private final MAXSwerveModule m_frontRight = new MAXSwerveModule(
      DriveConstants.kFrontRightDrivingCanId,
      DriveConstants.kFrontRightTurningCanId,
      DriveConstants.kFrontRightChassisAngularOffset);

  private final MAXSwerveModule m_rearLeft = new MAXSwerveModule(
      DriveConstants.kRearLeftDrivingCanId,
      DriveConstants.kRearLeftTurningCanId,
      DriveConstants.kBackLeftChassisAngularOffset);

  private final MAXSwerveModule m_rearRight = new MAXSwerveModule(
      DriveConstants.kRearRightDrivingCanId,
      DriveConstants.kRearRightTurningCanId,
      DriveConstants.kBackRightChassisAngularOffset);

  // Gyro sensörü
  private final ADXRS450_Gyro m_gyro = new ADXRS450_Gyro();

  // Robotun konumunu takip etmek için Odometry sınıfı
  SwerveDrivePoseEstimator m_poseEstimator = new SwerveDrivePoseEstimator(
      DriveConstants.kDriveKinematics,
      Rotation2d.fromDegrees(-m_gyro.getAngle()),
      new SwerveModulePosition[] {
          m_frontLeft.getPosition(),
          m_frontRight.getPosition(),
          m_rearLeft.getPosition(),
          m_rearRight.getPosition()
      },
      new Pose2d());

  /** Yeni bir DriveSubsystem oluşturur. */
  public DriveSubsystem() {
    // MAXSwerve şablonu için kullanım raporu
    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_MaxSwerve);
    RobotConfig config;
    try {
      config = RobotConfig.fromGUISettings();
      AutoBuilder.configure(
          this::getPose, // Robot konumu sağlayıcısı
          this::resetOdometry, // Odometriyi sıfırlama yöntemi
          this::getRobotRelativeSpeeds, // Şasi hızı sağlayıcısı (ROBOT RELATIVE OLMALI)
          (speeds, feedforwards) -> driveRobotRelative(speeds), // Robotu sürme yöntemi
          new PPHolonomicDriveController( // Holonomik sürüş kontrolcüsü
              new PIDConstants(5, 0, 0.17), // Çeviri (Translation) PID sabitleri
              new PIDConstants(5, 0.7, 0.09) // Dönüş (Rotation) PID sabitleri
          ),
          config, // Robot yapılandırması
          () -> {
            // Kırmızı ittifak için yolun aynalanıp aynalanmayacağını belirleyen mantık
            var alliance = DriverStation.getAlliance();
            if (alliance.isPresent()) {
              return alliance.get() == DriverStation.Alliance.Red;
            }
            return false;
          },
          this // Bu subsystem referansı
      );
    } catch (Exception e) {
      e.printStackTrace();
    }
  }

  public void driveRobotRelative(ChassisSpeeds speeds) {
    double carpan = 0.35;
    this.drive(speeds.vxMetersPerSecond * 0.85, speeds.vyMetersPerSecond * 0.85, speeds.omegaRadiansPerSecond * carpan,
        false);
  }

  public ChassisSpeeds getRobotRelativeSpeeds() {
    return DriveConstants.kDriveKinematics.toChassisSpeeds(m_frontLeft.getState(),
        m_frontRight.getState(),
        m_rearLeft.getState(),
        m_rearRight.getState());
  }

  @Override
  public void periodic() {
    // Odometriyi periyodik olarak güncelle
    m_poseEstimator.update(
        Rotation2d.fromDegrees(-m_gyro.getAngle()),
        new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_rearLeft.getPosition(),
            m_rearRight.getPosition()
        });
  }

  /**
   * Robotun şu anki tahmini konumunu döndürür.
   *
   * @return Konum (Pose).
   */
  public Pose2d getPose() {
    return m_poseEstimator.getEstimatedPosition();
  }

  /**
   * Odometriyi belirtilen konuma sıfırlar.
   *
   * @param pose Odometrinin ayarlanacağı konum.
   */
  public void resetOdometry(Pose2d pose) {
    m_poseEstimator.resetPosition(
        Rotation2d.fromDegrees(-m_gyro.getAngle()),
        new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_rearLeft.getPosition(),
            m_rearRight.getPosition()
        },
        pose);
  }

  /**
   * Vision verilerini odometriye ekler.
   */
  public void addVisionMeasurement(Pose2d visionRobotPose, double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    m_poseEstimator.addVisionMeasurement(visionRobotPose, timestampSeconds, visionMeasurementStdDevs);
  }

  /**
   * Joystick verilerini kullanarak robotu sürme yöntemi.
   *
   * @param xSpeed        Robotun x yönündeki hızı (ileri).
   * @param ySpeed        Robotun y yönündeki hızı (yanal).
   * @param rot           Robotun dönüş hızı.
   * @param fieldRelative Hızların sahaya göre mi olduğu.
   */
  public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative) {
    // Komut edilen hızları uygun birimlere dönüştür
    double xSpeedDelivered = xSpeed * DriveConstants.kMaxSpeedMetersPerSecond;
    double ySpeedDelivered = ySpeed * DriveConstants.kMaxSpeedMetersPerSecond;
    double rotDelivered = rot * DriveConstants.kMaxAngularSpeed;

    var swerveModuleStates = DriveConstants.kDriveKinematics.toSwerveModuleStates(
        fieldRelative
            ? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeedDelivered, ySpeedDelivered, rotDelivered,
                Rotation2d.fromDegrees(-m_gyro.getAngle()))
            : new ChassisSpeeds(xSpeedDelivered, ySpeedDelivered, rotDelivered));
    SwerveDriveKinematics.desaturateWheelSpeeds(
        swerveModuleStates, DriveConstants.kMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(swerveModuleStates[0]);
    m_frontRight.setDesiredState(swerveModuleStates[1]);
    m_rearLeft.setDesiredState(swerveModuleStates[2]);
    m_rearRight.setDesiredState(swerveModuleStates[3]);
  }

  /**
   * Tekerlekleri hareketi önlemek için X formasyonuna getirir.
   */
  public void setX() {
    m_frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    m_frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
  }

  /**
   * Swerve Modül durumlarını ayarlar.
   *
   * @param desiredStates İstenen SwerveModule durumları.
   */
  public void setModuleStates(SwerveModuleState[] desiredStates) {
    SwerveDriveKinematics.desaturateWheelSpeeds(
        desiredStates, DriveConstants.kMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(desiredStates[0]);
    m_frontRight.setDesiredState(desiredStates[1]);
    m_rearLeft.setDesiredState(desiredStates[2]);
    m_rearRight.setDesiredState(desiredStates[3]);
  }

  /** Enkodörleri sıfırlar. */
  public void resetEncoders() {
    m_frontLeft.resetEncoders();
    m_rearLeft.resetEncoders();
    m_frontRight.resetEncoders();
    m_rearRight.resetEncoders();
  }

  /** Robotun yönünü sıfırlar. */
  public void zeroHeading() {
    m_gyro.reset();
  }

  public Command sifirla() {
    return runOnce(() -> {
      m_gyro.reset();
    });
  }

  /**
   * Robotun yönünü (heading) döndürür.
   *
   * @return Derece cinsinden robot yönü (-180 ile 180 arası).
   */
  public double getHeading() {
    return Rotation2d.fromDegrees(-m_gyro.getAngle()).getDegrees();
  }

  /**
   * Robotun dönüş hızını döndürür.
   *
   * @return Saniyede derece cinsinden dönüş hızı.
   */
  public double getTurnRate() {
    return m_gyro.getRate() * (DriveConstants.kGyroReversed ? -1.0 : 1.0);
  }
}