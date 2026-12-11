// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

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
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.ADXRS450_Gyro;
import frc.robot.Constants.DriveConstants;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


public class DriveSubsystem extends SubsystemBase {
  // MAXSwerveModule'larını oluşturun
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

  // Robot pozisyonunu takip etmek için Odometri sınıfı
  SwerveDriveOdometry m_odometry = new SwerveDriveOdometry(
      DriveConstants.kDriveKinematics,
      Rotation2d.fromDegrees(-m_gyro.getAngle()),
      new SwerveModulePosition[] {
          m_frontLeft.getPosition(),
          m_frontRight.getPosition(),
          m_rearLeft.getPosition(),
          m_rearRight.getPosition()
      });

  /** Yeni bir DriveSubsystem oluşturur. */
  public DriveSubsystem() {
    // MAXSwerve şablonu için kullanım raporlaması
    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_MaxSwerve);
    RobotConfig config;
      try{
        config = RobotConfig.fromGUISettings();
        AutoBuilder.configure(
            this::getPose, // Robot pozisyon sağlayıcısı
            this::resetOdometry, // Odometriyi sıfırlama yöntemi (otonomunuzda bir başlangıç pozu varsa çağrılacaktır)
            this::getRobotRelativeSpeeds, // ChassisSpeeds sağlayıcısı. ROBOT RELATIVE OLMALIDIR
            (speeds, feedforwards) -> driveRobotRelative(speeds), // ROBOT RELATIVE ChassisSpeeds verildiğinde robotu sürecek yöntem. Ayrıca isteğe bağlı olarak modül ileri beslemelerini (feedforwards) verir
            new PPHolonomicDriveController( // PPHolonomicDriveController, holonomik sürüş sistemleri için yerleşik yol takip kontrolörüdür
                    new PIDConstants(5,0,0.17), // Öteleme (Translation) PID sabitleri
                    new PIDConstants(5, 0.7, 0.09) // Dönme (Rotation) PID sabitleri
            ),
            config, // Robot yapılandırması
            () -> {
              // Yolun kırmızı ittifak için ne zaman aynalanacağını kontrol eden boolean sağlayıcı.
              // Bu, takip edilen yolu sahanın kırmızı tarafına çevirecektir.
              // BAŞLANGIÇ NOKTASI (ORIGIN) MAVİ TARAFTA KALACAKTIR.

              var alliance = DriverStation.getAlliance();
              if (alliance.isPresent()) {
                return alliance.get() == DriverStation.Alliance.Red;
              }
              return false;
            },
            this // Gereksinimleri ayarlamak için bu subsystem'e referans
    );
      } catch (Exception e) {
        // Gerektiğinde istisnayı (exception) yönetin
        e.printStackTrace();
      }
  
      // AutoBuilder'ı en son yapılandırın
      
    }
    public void driveRobotRelative(ChassisSpeeds speeds){
      double carpan=0.35;
      this.drive(speeds.vxMetersPerSecond*0.85,speeds.vyMetersPerSecond*0.85,speeds.omegaRadiansPerSecond*carpan,false);
    }
    public ChassisSpeeds getRobotRelativeSpeeds(){
      return DriveConstants.kDriveKinematics.toChassisSpeeds(m_frontLeft.getState(),
                                                             m_frontRight.getState(),
                                                             m_rearLeft.getState(),
                                                             m_rearRight.getState());
  
  }
  @Override
  public void periodic() {
    // Periyodik blokta odometriyi güncelleyin
    m_odometry.update(
        Rotation2d.fromDegrees(-m_gyro.getAngle()),
        new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_rearLeft.getPosition(),
            m_rearRight.getPosition()
        });
  }

  /**
   * Robotun o anki tahmini pozisyonunu (pose) döndürür.
   *
   * @return Pozisyon (pose).
   */
  public Pose2d getPose() {
    return m_odometry.getPoseMeters();
  }

  /**
   * Odometriyi belirtilen pozisyona sıfırlar.
   *
   * @param pose Odometrinin ayarlanacağı pozisyon.
   */
  public void resetOdometry(Pose2d pose) {
    m_odometry.resetPosition(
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
   * Joystick bilgisini kullanarak robotu sürme yöntemi.
   *
   * @param xSpeed        Robotun x yönündeki hızı (ileri).
   * @param ySpeed        Robotun y yönündeki hızı (yanlamasına).
   * @param rot           Robotun açısal hızı.
   * @param fieldRelative Sağlanan x ve y hızlarının sahaya göre 
   *                      (field relative) olup olmadığı.
   */
  public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative) {
    // Komut edilen hızları sürüş sistemi için doğru birimlere dönüştürün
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
   * Hareketi önlemek için tekerlekleri X formasyonuna sokar.
   */
  public void setX() {
    m_frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    m_frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
  }

  /**
   * Swerve ModuleStates (modül durumlarını) ayarlar.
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

  /** Sürüş enkoderlerini şu anki konumları 0 olacak şekilde sıfırlar. */
  public void resetEncoders() {
    m_frontLeft.resetEncoders();
    m_rearLeft.resetEncoders();
    m_frontRight.resetEncoders();
    m_rearRight.resetEncoders();
  }

  /** Robotun yönünü (heading) sıfırlar. */
  public void zeroHeading() {
    m_gyro.reset();
  }

  public Command sifirla(){
        return runOnce(() -> {
            m_gyro.reset();
        });
  }
  /**
   * Robotun yönünü (heading) döndürür.
   *
   * @return Derece cinsinden robotun yönü, -180 ile 180 arası
   */
  public double getHeading() {
    return Rotation2d.fromDegrees(-m_gyro.getAngle()).getDegrees();
  }

  /**
   * Robotun dönüş hızını döndürür.
   *
   * @return Saniye başına derece cinsinden robotun dönüş hızı
   */
  public double getTurnRate() {
    return m_gyro.getRate() * (DriveConstants.kGyroReversed ? -1.0 : 1.0);
  }
}