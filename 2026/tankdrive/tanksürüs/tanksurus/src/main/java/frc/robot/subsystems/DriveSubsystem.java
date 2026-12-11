package frc.robot.subsystems;

import com.ctre.phoenix.motorcontrol.InvertType;
import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.SupplyCurrentLimitConfiguration;
import com.ctre.phoenix.motorcontrol.can.WPI_TalonSRX;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;

public class DriveSubsystem extends SubsystemBase {
  // Sol taraf: Talon + Spark
  private final WPI_TalonSRX m_solOn = new WPI_TalonSRX(DriveConstants.kSolOnCanId);
  private final Spark m_solArka = new Spark(DriveConstants.kSolArkaPwmPort);

  // Sağ taraf: iki Talon
  private final WPI_TalonSRX m_sagOn = new WPI_TalonSRX(DriveConstants.kSagOnCanId);
  private final WPI_TalonSRX m_sagArka = new WPI_TalonSRX(DriveConstants.kSagArkaCanId);

  private final DifferentialDrive m_drive;

  public DriveSubsystem() {
    // Tüm Talonlara aynı ayarlar: fabrika ayarı, Brake modu, akım limiti
    for (WPI_TalonSRX talon : new WPI_TalonSRX[] {m_solOn, m_sagOn, m_sagArka}) {
      talon.configFactoryDefault();
      talon.setNeutralMode(NeutralMode.Brake);
      talon.configSupplyCurrentLimit(
          new SupplyCurrentLimitConfiguration(
              DriveConstants.kAkimLimitiAktif,
              DriveConstants.kAkimLimiti,
              DriveConstants.kPikAkim,
              DriveConstants.kPikSure));
    }

    // Sol taraf: Spark takip desteklemediği için aşağıda Talon ile birlikte sürülür
    m_solOn.setInverted(DriveConstants.kSolTers);
    m_solArka.setInverted(DriveConstants.kSolTers);

    // Sağ taraf: arka Talon donanımsal olarak öndekini takip eder
    m_sagOn.setInverted(DriveConstants.kSagTers);
    m_sagArka.follow(m_sagOn);
    m_sagArka.setInverted(InvertType.FollowMaster);

    // Sol çıkış hem Talon'a hem Spark'a aynı anda verilir
    m_drive =
        new DifferentialDrive(
            hiz -> {
              m_solOn.set(hiz);
              m_solArka.set(hiz);
            },
            hiz -> m_sagOn.set(hiz));

    m_drive.setDeadband(DriveConstants.kDeadband);
    m_drive.setMaxOutput(DriveConstants.kSurusHizLimiti);
  }

  @Override
  public void periodic() {
    // Test sırasında motorların ve akımların takibi için
    SmartDashboard.putNumber("Sol Cikis", m_solOn.get());
    SmartDashboard.putNumber("Sag Cikis", m_sagOn.get());
    SmartDashboard.putNumber("Sol On Akim", m_solOn.getSupplyCurrent());
    SmartDashboard.putNumber("Sag On Akim", m_sagOn.getSupplyCurrent());
    SmartDashboard.putNumber("Sag Arka Akim", m_sagArka.getSupplyCurrent());
  }

  public void tankDrive(double solHiz, double sagHiz) {
    m_drive.tankDrive(solHiz, sagHiz, DriveConstants.kSquareInputs);
  }

  public void arcadeDrive(double ileriHiz, double donusHizi) {
    m_drive.arcadeDrive(ileriHiz, donusHizi, DriveConstants.kSquareInputs);
  }

  
  public void stopMotors() {
    m_drive.stopMotor();
  }
}