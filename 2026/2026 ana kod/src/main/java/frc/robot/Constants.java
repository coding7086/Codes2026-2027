// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;

public final class Constants {

  public static final class TopConstants {
    // Shooter and intake CAN IDs
    public static final int OnMotorCanId = 9;
    public static final int UstMotorCanId = 10;
    public static final int Ustmotor2CanId = 11;
    public static final int intakemotorCanId = 12;

    public static final double supportKol = 0.5;

    // Shooter PID Constants
    public static final double kShooterP = 0.0008;
    public static final double kShooterI = 0.0;
    public static final double kShooterD = 0.0;
    public static final double kShooterFF = 0.000176;
    public static final double kShooterMaxOutput = 1.0;
    public static final double kShooterMinOutput = -1.0;
  }

  public static final class KolConstants {
    // Silecek kolu motor PWM portları
    public static final int silecekMotorPWM = 2;
    public static final int silecekAltLimitDIOPort = 0;
  }

  public static final class DriveConstants {
    // Driving and turning CAN IDs
    public static final int kFrontLeftDrivingCanId = 7;
    public static final int kRearLeftDrivingCanId = 3;
    public static final int kFrontRightDrivingCanId = 5;
    public static final int kRearRightDrivingCanId = 1;

    public static final int kFrontLeftTurningCanId = 8;
    public static final int kRearLeftTurningCanId = 4;
    public static final int kFrontRightTurningCanId = 6;
    public static final int kRearRightTurningCanId = 2;

    // Kısıtlama kaldırıldı: Motor ve dişli oranının gerçek fiziksel tam hızı (4.8 m/s)
    public static final double kMaxSpeedMetersPerSecond = ModuleConstants.kDriveWheelFreeSpeedRps;
    public static final double kMaxAngularSpeed = 2 * Math.PI;

    // Chassis configuration
    public static final double kTrackWidth = Units.inchesToMeters(26.5);
    public static final double kWheelBase = Units.inchesToMeters(26.5);

    public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
        new Translation2d(kWheelBase / 2,  kTrackWidth / 2),
        new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));

    // Angular offsets of the modules relative to the chassis in radians
    public static final double kFrontLeftChassisAngularOffset = -Math.PI / 2;
    public static final double kFrontRightChassisAngularOffset = 0;
    public static final double kBackLeftChassisAngularOffset = Math.PI;
    public static final double kBackRightChassisAngularOffset = Math.PI / 2;

    public static final boolean kGyroReversed = false;
  }

  public static final class ModuleConstants {
    public static final int kDrivingMotorPinionTeeth = 14;

    public static final double kDrivingMotorFreeSpeedRps = NeoMotorConstants.kFreeSpeedRpm / 60.0;
    public static final double kWheelDiameterMeters = 0.0762;
    public static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
    public static final double kDrivingMotorReduction = (45.0 * 22.0) / (kDrivingMotorPinionTeeth * 15.0);
    public static final double kDriveWheelFreeSpeedRps = (kDrivingMotorFreeSpeedRps * kWheelCircumferenceMeters)
        / kDrivingMotorReduction;
  }

  public static final class OIConstants {
    public static final int kDriverControllerPort = 0;
    public static final double kDriveDeadband = 0.11;
    public static final int kSupportControllerPort = 1;
  }

  public static final class AutoConstants {
    public static final double kMaxSpeedMetersPerSecond = ModuleConstants.kDriveWheelFreeSpeedRps;
    public static final double kMaxAccelerationMetersPerSecondSquared = 4.0;
    public static final double kMaxAngularSpeedRadiansPerSecond = 2 * Math.PI;
    public static final double kMaxAngularSpeedRadiansPerSecondSquared = 2 * Math.PI;

    public static final double kPXController = 1.0;
    public static final double kPYController = 1.0;
    public static final double kPThetaController = 1.0;

    public static final TrapezoidProfile.Constraints kThetaControllerConstraints = new TrapezoidProfile.Constraints(
        kMaxAngularSpeedRadiansPerSecond, kMaxAngularSpeedRadiansPerSecondSquared);
  }

  public static final class NeoMotorConstants {
    public static final double kFreeSpeedRpm = 5676.0;
  }

  public static final class FieldConstants {
    public static final Translation2d kHubLocation = new Translation2d(0.0, 0.0);
  }

  public static final class VisionConstants {
    public static final double kCameraHeightMeters = 0.56;
    public static final double kTargetHeightMeters = 1.8;
    public static final double kCameraMountAngleDeg = 20.0;
  }

  public static final class SOTMConstants {
    public static final double kBallSpeedMps = 15.0;
    public static final double kAimP = 0.05;
    public static final double kAimI = 0.0;
    public static final double kAimD = 0.005;
  }

  public static final class KitlemeConstants {
    public static final double kStrafeP = 0.05;
    public static final double kStrafeI = 0.0;
    public static final double kStrafeD = 0.005;

    public static final double kRotationP = 0.06;
    public static final double kRotationI = 0.0;
    public static final double kRotationD = 0.008;

    public static final double kMaxOutput = 1.0;
    public static final double kToleranceDegrees = 0.5;
  }
}
