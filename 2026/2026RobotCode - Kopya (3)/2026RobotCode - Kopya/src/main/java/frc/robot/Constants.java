// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;

/**
 * Constants sınıfı, robot genelindeki sayısal veya boolean sabitleri tutmak için 
 * uygun bir yer sağlar. Bu sınıf başka bir amaçla kullanılmamalıdır. Tüm sabitler 
 * global olarak (yani public static) bildirilmelidir. Bu sınıfın içine fonksiyonel 
 * hiçbir şey koymayın.
 *
 * <p>
 * Sabitlerin ihtiyaç duyulduğu yerlerde, yazım kalabalığını azaltmak için bu sınıfın 
 * (veya iç sınıflarından birinin) statik olarak içe aktarılması (static import) önerilir.
 */
public final class Constants {


  public static final class TopConstants{
    public static final int UstMotorCanId = 10;
    public static final int OnMotorCanId = 9;
  }

  public static final class VisionConstants {
    public static final String kLimelightName       = "limelight";
    // Kameradan yerden olan yükseklik (metre) — robotta ölçülerek ayarlanmalı
    public static final double kCameraHeightMeters      = 0.45;
    // Kametranın öne eğim açısı (derece) — robotta ölçülerek ayarlanmalı
    public static final double kCameraMountAngleDegrees = 25.0;
    // Görseldeki özel hedef yapısının yükseklik noktası (metre) 
    // Not: Hedefin tam merkez noktasına göre sahada ölçülüp ayarlanmalıdır.
    public static final double kTargetHeightMeters      = 1.82; 
    // Limelight Pipeline Indeksleri
    public static final int kAprilTagPipeline = 0;
    public static final int kTargetPipeline   = 1;
  }

  public static final class ShooterConstants {
    // FORMÜL: Atış Gücü (duty cycle) = kSlope * mesafe(m) + kIntercept
    // Bu değerler sahada test edilerek (top kısa düşerse intercept, uzak mesafe tutmazsa slope) ayarlanmalı.
    public static final double kSlope     = 0.06;
    public static final double kIntercept = 0.40;
    public static final double kMinDuty   = 0.45;
    public static final double kMaxDuty   = 0.95;
  }

  public static final class DriveConstants {
    
    // SPARK MAX CAN ID'leri
    public static final int kFrontLeftDrivingCanId = 1;
    public static final int kRearLeftDrivingCanId = 5;
    public static final int kFrontRightDrivingCanId = 3;
    public static final int kRearRightDrivingCanId = 7;

    public static final int kFrontLeftTurningCanId = 2;
    public static final int kRearLeftTurningCanId = 6;
    public static final int kFrontRightTurningCanId = 4;
    public static final int kRearRightTurningCanId = 8;


    public static final double kMaxSpeedMetersPerSecond = 3;
    public static final double kMaxAngularSpeed = 2 * Math.PI; 

    // Şasi yapılandırması
    public static final double kTrackWidth = Units.inchesToMeters(26.5);
    // Robottaki sağ ve sol tekerleklerin merkezleri arasındaki mesafe
    public static final double kWheelBase = Units.inchesToMeters(26.5);
    // Robottaki ön ve arka tekerlekler arasındaki mesafe
    public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
        new Translation2d(kWheelBase / 2,  kTrackWidth / 2),
        new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));

    // Modüllerin şasiye göre radyan cinsinden açısal ofsetleri
    public static final double kFrontLeftChassisAngularOffset = -Math.PI / 2;
    public static final double kFrontRightChassisAngularOffset = 0;
    public static final double kBackLeftChassisAngularOffset = Math.PI;
    public static final double kBackRightChassisAngularOffset = Math.PI / 2;

    public static final boolean kGyroReversed = false;
  }

  public static final class ModuleConstants {
    // MAXSwerve modülü üç pinyon dişlisinden biriyle yapılandırılabilir: 12T,
    // 13T veya 14T. Bu, modülün sürüş hızını değiştirir (daha fazla dişe sahip 
    // bir pinyon dişlisi, daha hızlı giden bir robotla sonuçlanacaktır).
    public static final int kDrivingMotorPinionTeeth = 14;

    // Sürüş motoru dönüştürme faktörleri ve ileri besleme (feed forward) için gerekli hesaplamalar
    public static final double kDrivingMotorFreeSpeedRps = NeoMotorConstants.kFreeSpeedRpm / 60;
    public static final double kWheelDiameterMeters = 0.0762;
    public static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
    // Tekerleğin konik dişlisinde 45 diş, birinci kademe düz dişlide 22 diş, 
    // konik pinyonda 15 diş
    public static final double kDrivingMotorReduction = (45.0 * 22) / (kDrivingMotorPinionTeeth * 15);
    public static final double kDriveWheelFreeSpeedRps = (kDrivingMotorFreeSpeedRps * kWheelCircumferenceMeters)
        / kDrivingMotorReduction;
  }

  public static final class OIConstants {
    public static final int kDriverControllerPort = 0;
    public static final double kDriveDeadband = 0.11;
  }

  public static final class AutoConstants {
    public static final double kMaxSpeedMetersPerSecond = 3;
    public static final double kMaxAccelerationMetersPerSecondSquared = 3;
    public static final double kMaxAngularSpeedRadiansPerSecond = Math.PI;
    public static final double kMaxAngularSpeedRadiansPerSecondSquared = Math.PI;

    public static final double kPXController = 1*0.6;
    public static final double kPYController = 1*0.6;
    public static final double kPThetaController = 1*0.6;

    // Hareket profilli robot açısı kontrolörü için kısıtlama
    public static final TrapezoidProfile.Constraints kThetaControllerConstraints = new TrapezoidProfile.Constraints(
        kMaxAngularSpeedRadiansPerSecond, kMaxAngularSpeedRadiansPerSecondSquared);
  }

  public static final class NeoMotorConstants {
    public static final double kFreeSpeedRpm = 5676;
  }
}
