package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;

public final class Constants {

  public static final class DriveConstants {
    // Max hızlar (kendi robotunuza göre ayarlayın)
    public static final double kMaxSpeedMetersPerSecond = 4.8;
    public static final double kMaxAngularSpeed = 2 * Math.PI; // rad/s

    // Joystick yumuşatma (birim/saniye). 3.0 => 0'dan 1'e ~0.33 sn
    public static final double kTranslationSlewRate = 4.0;
    public static final double kRotationSlewRate = 4.0;

    // Şasi ölçüleri: tekerlek merkezleri arası mesafe (KENDİ ROBOTUNUZU ÖLÇÜN)
    public static final double kTrackWidth = Units.inchesToMeters(26.5); // sol-sağ
    public static final double kWheelBase = Units.inchesToMeters(26.5);  // ön-arka

    public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
        new Translation2d(kWheelBase / 2, kTrackWidth / 2),    // FL
        new Translation2d(kWheelBase / 2, -kTrackWidth / 2),   // FR
        new Translation2d(-kWheelBase / 2, kTrackWidth / 2),   // RL
        new Translation2d(-kWheelBase / 2, -kTrackWidth / 2)); // RR

    // DÜZELTME: Robotun ön tarafı INTAKE olacak şekilde tüm açılara +Math.PI eklendi
    public static final double kFrontLeftChassisAngularOffset = -Math.PI / 2;
    public static final double kFrontRightChassisAngularOffset = 0; 
    public static final double kBackLeftChassisAngularOffset = Math.PI;
    public static final double kBackRightChassisAngularOffset = Math.PI / 2;

    // SPARK MAX CAN ID'leri (kendi ID'lerinize göre değiştirin)
    public static final int kFrontLeftDrivingCanId = 1;
    public static final int kRearLeftDrivingCanId = 5;
    public static final int kFrontRightDrivingCanId = 3;
    public static final int kRearRightDrivingCanId = 7;

    public static final int kFrontLeftTurningCanId = 2;
    public static final int kRearLeftTurningCanId = 6;
    public static final int kFrontRightTurningCanId = 4;
    public static final int kRearRightTurningCanId = 8;

    // DÜZELTME: ADXRS450 cayrosunun WPILib standartlarına uyması için true yapıldı
    public static final boolean kGyroReversed = true;
  }

  public static final class ModuleConstants {
    // MAXSwerve pinyon dişi sayısı: 12, 13 veya 14 (kitinize bakın)
    public static final int kDrivingMotorPinionTeeth = 14;

    public static final double kDrivingMotorFreeSpeedRps = NeoMotorConstants.kFreeSpeedRpm / 60;
    public static final double kWheelDiameterMeters = 0.0762; // 3 inç
    public static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
    // 45 diş bevel dişli, 22 diş spur, 15 diş bevel pinyon
    public static final double kDrivingMotorReduction =
        (45.0 * 22) / (kDrivingMotorPinionTeeth * 15);
    public static final double kDriveWheelFreeSpeedRps =
        (kDrivingMotorFreeSpeedRps * kWheelCircumferenceMeters) / kDrivingMotorReduction;
  }

  public static final class OIConstants {
    public static final int kDriverControllerPort = 0;
    public static final double kDriveDeadband = 0.05;

    // NOT: Bu eksenler RobotContainer içinde doğrudan getLeftY() vb. olarak bağlandığı için 
    // sürüş yönü tamamen RobotContainer başındaki eksiler ve yukarıdaki kGyroReversed ile yönetilir.
    public static final int kForwardAxis = 1;   
    public static final int kStrafeAxis = 0;    
    public static final int kRotationAxis = 2;  
  }

  public static final class AutoConstants {
    public static final double kAutoDriveSpeed = 0.3;   // 0..1
    public static final double kAutoDriveTimeSeconds = 2.0;
  }

  public static final class NeoMotorConstants {
    public static final double kFreeSpeedRpm = 5676;
  }
}
