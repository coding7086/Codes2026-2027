package frc.robot.subsystems;

import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.ADXRS450_Gyro;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;

public class DriveSubsystem extends SubsystemBase {

  private static final double kDt = 0.020;

  // ---------------- Modüller ----------------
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

  private final MAXSwerveModule[] m_modules = {
      m_frontLeft, m_frontRight, m_rearLeft, m_rearRight
  };

  // ---------------- Donanım Tanımlamaları ----------------
  private final ADXRS450_Gyro m_gyro = new ADXRS450_Gyro();

  private final SwerveDriveOdometry m_odometry = new SwerveDriveOdometry(
      DriveConstants.kDriveKinematics,
      getGyroRotation(),
      getModulePositions());

  private final Field2d m_field = new Field2d();

  private final StructPublisher<Pose2d> m_posePublisher =
      NetworkTableInstance.getDefault()
          .getStructTopic("Swerve/Pose", Pose2d.struct).publish();

  private final StructArrayPublisher<SwerveModuleState> m_desiredStatesPublisher =
      NetworkTableInstance.getDefault()
          .getStructArrayTopic("Swerve/DesiredStates", SwerveModuleState.struct).publish();

  private final StructArrayPublisher<SwerveModuleState> m_measuredStatesPublisher =
      NetworkTableInstance.getDefault()
          .getStructArrayTopic("Swerve/MeasuredStates", SwerveModuleState.struct).publish();

  private final SlewRateLimiter m_xLimiter = new SlewRateLimiter(DriveConstants.kTranslationSlewRate);
  private final SlewRateLimiter m_yLimiter = new SlewRateLimiter(DriveConstants.kTranslationSlewRate);
  private final SlewRateLimiter m_rotLimiter = new SlewRateLimiter(DriveConstants.kRotationSlewRate);

  public DriveSubsystem() {
    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_MaxSwerve);
    SmartDashboard.putData("Field", m_field);
    
    // Sensörü donanımsal olarak sıfırla
    m_gyro.reset();
  }

  @Override
  public void periodic() {
    // Odometriyi doğrudan sensörlerden gelen gerçek verilerle günceller
    m_odometry.update(getGyroRotation(), getModulePositions());

    Pose2d pose = getPose();
    m_field.setRobotPose(pose);
    m_posePublisher.set(pose);
    m_measuredStatesPublisher.set(getModuleStates());

    SmartDashboard.putNumber("Drive/HeadingDeg", getHeading());
    SmartDashboard.putNumber("Drive/TurnRateDegPerSec", getTurnRate());
  }

  public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative) {
    double x = m_xLimiter.calculate(xSpeed) * DriveConstants.kMaxSpeedMetersPerSecond;
    double y = m_yLimiter.calculate(ySpeed) * DriveConstants.kMaxSpeedMetersPerSecond;
    double w = m_rotLimiter.calculate(rot) * DriveConstants.kMaxAngularSpeed;

    ChassisSpeeds speeds = fieldRelative
        ? ChassisSpeeds.fromFieldRelativeSpeeds(x, y, w, getGyroRotation())
        : new ChassisSpeeds(x, y, w);

    setChassisSpeeds(speeds);
  }

  public void driveRobotRelative(ChassisSpeeds speeds) {
    setChassisSpeeds(speeds);
  }

  private void setChassisSpeeds(ChassisSpeeds speeds) {
    speeds = ChassisSpeeds.discretize(speeds, kDt);
    SwerveModuleState[] states = DriveConstants.kDriveKinematics.toSwerveModuleStates(speeds);
    setModuleStates(states);
  }

  public void setModuleStates(SwerveModuleState[] desiredStates) {
    SwerveDriveKinematics.desaturateWheelSpeeds(
        desiredStates, DriveConstants.kMaxSpeedMetersPerSecond);
    for (int i = 0; i < m_modules.length; i++) {
      m_modules[i].setDesiredState(desiredStates[i]);
    }
    m_desiredStatesPublisher.set(desiredStates);
  }

  public void stop() {
    m_xLimiter.reset(0);
    m_yLimiter.reset(0);
    m_rotLimiter.reset(0);
    setChassisSpeeds(new ChassisSpeeds());
  }

  public void setX() {
    m_frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    m_frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
  }

  public Pose2d getPose() {
    return m_odometry.getPoseMeters();
  }

  public void resetOdometry(Pose2d pose) {
    m_odometry.resetPosition(getGyroRotation(), getModulePositions(), pose);
  }

  public ChassisSpeeds getRobotRelativeSpeeds() {
    return DriveConstants.kDriveKinematics.toChassisSpeeds(getModuleStates());
  }

  public SwerveModuleState[] getModuleStates() {
    return new SwerveModuleState[] {
        m_frontLeft.getState(), m_frontRight.getState(),
        m_rearLeft.getState(), m_rearRight.getState()
    };
  }

  public SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
        m_frontLeft.getPosition(), m_frontRight.getPosition(),
        m_rearLeft.getPosition(), m_rearRight.getPosition()
    };
  }

  public void resetEncoders() {
    for (MAXSwerveModule m : m_modules) {
      m.resetEncoders();
    }
  }

  /**
   * Kumandadaki sol analoğa basıldığında tetiklenen sıfırlama komutu.
   * Sahadaki mevcut X ve Y konumunu korur fakat donanımsal açıyı 0 yapar.
   */
  public void zeroHeading() {
    m_gyro.reset();
    
    // Donanım sıfırlandığı için odometrinin yönünü de sahadaki konumu koruyarak sıfırlıyoruz.
    m_odometry.resetPosition(
        getGyroRotation(), 
        getModulePositions(), 
        new Pose2d(getPose().getTranslation(), new Rotation2d())
    );
  }

  /**
   * Robotun anlık yönünü derece cinsinden döndürür.
   */
  public double getHeading() {
    return getGyroRotation().getDegrees();
  }

  /**
   * Robotun anlık donanımsal dönüş hızını (derece/saniye) döndürür.
   */
  public double getTurnRate() {
    return m_gyro.getRate() * (DriveConstants.kGyroReversed ? -1.0 : 1.0);
  }

  /**
   * WPILib kinematik ve odometri sistemlerinin okuduğu donanımsal cayro açısı nesnesi.
   */
  private Rotation2d getGyroRotation() {
    // Constants.java içindeki kGyroReversed filtresine göre yönü belirler
    return Rotation2d.fromDegrees(m_gyro.getAngle() * (DriveConstants.kGyroReversed ? -1.0 : 1.0));
  }
}
