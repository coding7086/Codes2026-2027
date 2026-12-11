// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.RelativeEncoder;

import frc.robot.Configs;

public class MAXSwerveModule {
  private final SparkMax m_drivingSpark;
  private final SparkMax m_turningSpark;

  private final RelativeEncoder m_drivingEncoder;
  private final AbsoluteEncoder m_turningEncoder;

  private final SparkClosedLoopController m_drivingClosedLoopController;
  private final SparkClosedLoopController m_turningClosedLoopController;

  private double m_chassisAngularOffset = 0;
  private SwerveModuleState m_desiredState = new SwerveModuleState(0.0, new Rotation2d());

  /**
   * Bir MAXSwerveModule oluşturur ve sürüş ile dönüş motorlarını, 
   * enkoderleri ve PID kontrolörlerini yapılandırır. Bu yapılandırma, 
   * NEO'lar, SPARK'lar MAX ve bir Through Bore Enkoder ile oluşturulan 
   * REV MAXSwerve Modülüne özeldir.
   */
  public MAXSwerveModule(int drivingCANId, int turningCANId, double chassisAngularOffset) {
    m_drivingSpark = new SparkMax(drivingCANId, MotorType.kBrushless);
    m_turningSpark = new SparkMax(turningCANId, MotorType.kBrushless);

    m_drivingEncoder = m_drivingSpark.getEncoder();
    m_turningEncoder = m_turningSpark.getAbsoluteEncoder();

    m_drivingClosedLoopController = m_drivingSpark.getClosedLoopController();
    m_turningClosedLoopController = m_turningSpark.getClosedLoopController();

    // İlgili yapılandırmaları SPARK'lara uygulayın. SPARK'ı bilinen iyi bir 
    // duruma getirmek için yapılandırmayı uygulamadan önce parametreleri sıfırlayın. 
    // Bir güç döngüsünde (power cycle) ayarları kaybetmemek için ayarları SPARK'a kaydedin (persist).
    m_drivingSpark.configure(Configs.MAXSwerveModule.drivingConfig, ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
    m_turningSpark.configure(Configs.MAXSwerveModule.turningConfig, ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);

    m_chassisAngularOffset = chassisAngularOffset;
    m_desiredState.angle = new Rotation2d(m_turningEncoder.getPosition());
    m_drivingEncoder.setPosition(0);
  }

  /**
   * Modülün o anki durumunu (state) döndürür.
   *
   * @return Modülün o anki durumu.
   */
  public SwerveModuleState getState() {
    // Şasiye göre konumu elde etmek için enkoder konumuna şasi açısal ofsetini uygulayın.
    return new SwerveModuleState(m_drivingEncoder.getVelocity(),
        new Rotation2d(m_turningEncoder.getPosition() - m_chassisAngularOffset));
  }

  /**
   * Modülün o anki konumunu (position) döndürür.
   *
   * @return Modülün o anki konumu.
   */
  public SwerveModulePosition getPosition() {
    // Şasiye göre konumu elde etmek için enkoder konumuna şasi açısal ofsetini uygulayın.
    return new SwerveModulePosition(
        m_drivingEncoder.getPosition(),
        new Rotation2d(m_turningEncoder.getPosition() - m_chassisAngularOffset));
  }

  /**
   * Modül için istenen durumu (desired state) ayarlar.
   *
   * @param desiredState Hız ve açıyı içeren istenen durum.
   */
  public void setDesiredState(SwerveModuleState desiredState) {
    // İstenen duruma şasi açısal ofsetini uygulayın.
    SwerveModuleState correctedDesiredState = new SwerveModuleState();
    correctedDesiredState.speedMetersPerSecond = desiredState.speedMetersPerSecond;
    correctedDesiredState.angle = desiredState.angle.plus(Rotation2d.fromRadians(m_chassisAngularOffset));

    // 90 dereceden fazla dönmeyi önlemek için referans durumunu optimize edin.
    correctedDesiredState.optimize(new Rotation2d(m_turningEncoder.getPosition()));

    // Sürüş ve dönüş SPARK'larını ilgili setpoint'lerine doğru yönlendirin.
    m_drivingClosedLoopController.setReference(correctedDesiredState.speedMetersPerSecond, ControlType.kVelocity);
    m_turningClosedLoopController.setReference(correctedDesiredState.angle.getRadians(), ControlType.kPosition);

    m_desiredState = desiredState;
  }

  /** Tüm SwerveModule enkoderlerini sıfırlar. */
  public void resetEncoders() {
    m_drivingEncoder.setPosition(0);
  }
}
