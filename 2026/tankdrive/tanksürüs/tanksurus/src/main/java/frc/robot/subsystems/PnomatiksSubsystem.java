package frc.robot.subsystems;

import edu.wpi.first.wpilibj.Compressor;
import edu.wpi.first.wpilibj.DoubleSolenoid;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.PneumaticsConstants;

public class PnomatiksSubsystem extends SubsystemBase {
  private final Compressor m_kompresor =
      new Compressor(PneumaticsConstants.kPcmCanId, PneumaticsModuleType.CTREPCM);

  // 1. Piston
  private final DoubleSolenoid m_piston =
      new DoubleSolenoid(
          PneumaticsConstants.kPcmCanId,
          PneumaticsModuleType.CTREPCM,
          PneumaticsConstants.kPistonUzatKanal,
          PneumaticsConstants.kPistonCekKanal);

  // 2. Piston
  private final DoubleSolenoid m_piston2 =
      new DoubleSolenoid(
          PneumaticsConstants.kPcmCanId,
          PneumaticsModuleType.CTREPCM,
          PneumaticsConstants.kPiston2UzatKanal,
          PneumaticsConstants.kPiston2CekKanal);

  
  private final DoubleSolenoid.Value m_uzatDegeri =
      PneumaticsConstants.kPistonTers ? DoubleSolenoid.Value.kReverse : DoubleSolenoid.Value.kForward;
  private final DoubleSolenoid.Value m_cekDegeri =
      PneumaticsConstants.kPistonTers ? DoubleSolenoid.Value.kForward : DoubleSolenoid.Value.kReverse;

  public PnomatiksSubsystem() {
    // Basınç anahtarına göre kompresörü otomatik aç/kapat
    m_kompresor.enableDigital();
    
    // Robot açılırken tüm pistonlar içeride başlasın
    m_piston.set(m_cekDegeri);
    m_piston2.set(m_cekDegeri);
  }

  @Override
  public void periodic() {
    SmartDashboard.putBoolean("Kompresor Calisiyor", m_kompresor.isEnabled());
    SmartDashboard.putBoolean("Basinc Dusuk", m_kompresor.getPressureSwitchValue()); // true = basınç düşük
    
    // Piston durumlarını SmartDashboard'a gönder
    SmartDashboard.putBoolean("Piston 1 Disarida", pistonDisarida());
    SmartDashboard.putBoolean("Piston 2 Disarida", piston2Disarida());
  }

  
  public boolean pistonDisarida() { return m_piston.get() == m_uzatDegeri; }
  public void uzat() { m_piston.set(m_uzatDegeri); }
  public void cek() { m_piston.set(m_cekDegeri); }
  public void degistir() { if (pistonDisarida()) { cek(); } else { uzat(); } }

  
  public boolean piston2Disarida() { return m_piston2.get() == m_uzatDegeri; }
  public void uzatPiston2() { m_piston2.set(m_uzatDegeri); }
  public void cekPiston2() { m_piston2.set(m_cekDegeri); }
  public void degistirPiston2() { if (piston2Disarida()) { cekPiston2(); } else { uzatPiston2(); } }



  
  public Command uzatKomutu() { return runOnce(this::uzat); }
  public Command cekKomutu() { return runOnce(this::cek); }
  public Command degistirKomutu() { return runOnce(this::degistir); }

  public Command uzatPiston2Komutu() { return runOnce(this::uzatPiston2); }
  public Command cekPiston2Komutu() { return runOnce(this::cekPiston2); }
  public Command degistirPiston2Komutu() { return runOnce(this::degistirPiston2); }

}
