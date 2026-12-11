package frc.robot.commands.Ortaotonom;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.TopSubsystem;
import frc.robot.subsystems.VisionSubsystem;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;

/**
 * Robot geriye gider, 180 derece sağa döner, 
 * Limelight ile hedef mesafesini okur,
 * ve TopSubsystem üzerinden hesaplanan hıza göre atış yapar.
 * (2026age projesindeki orijinal mantık ve dönüş birleştirilmiştir)
 *
 * Aşamalar:
 *  1) GERI_GIT  - robot geriye gider, atıcı ısınır, mesafe güncellenir
 *  2) DONUS     - robot 180 derece sağa döner (Yeni özellik)
 *  3) SPIN_UP   - robot durur, atıcı tam hıza gelir (mesafe sabitlenir)
 *  4) ATES      - besleme (ön motor) devreye girer, top atılır
 *  5) BITTI     - işlem biter motorlar durur
 */
public class GeriGidVeHesapFirlat extends Command {

    private final DriveSubsystem m_drive;
    private final TopSubsystem m_topSubsystem;
    private final VisionSubsystem m_vision;

    private final Timer m_timer = new Timer();
    private double m_speed = -0.76; 
    private double m_targetHeading;

    private enum Asama { GERI_GIT, DONUS, SPIN_UP, ATES, BITTI }
    private Asama m_asama;

    private static final double GERI_GIT_SURE = 1.0;
    private static final double SPIN_UP_SURE  = 0.4;
    private static final double ATES_SURE     = 0.7;
    private static final double GERI_HIZ      = -0.25;
    private static final double MAX_DONUS_SURE = 2.0;
    private static final double DONUS_TOLERANS = 3.0;

    // Uzaklık -> Hız Dönüşüm Haritası (TopSubsystem ile uyumlu)
    private final InterpolatingDoubleTreeMap m_speedMap = new InterpolatingDoubleTreeMap();

    public GeriGidVeHesapFirlat(DriveSubsystem drive,
                                TopSubsystem topSubsystem,
                                VisionSubsystem vision) {
        m_drive = drive;
        m_topSubsystem = topSubsystem;
        m_vision = vision;
        addRequirements(drive, topSubsystem);
        
        // Mesafe (metre) -> Motor Hızı
        m_speedMap.put(1.0, -0.76);
        m_speedMap.put(2.0, -0.78);
        m_speedMap.put(3.0, -0.9);
        m_speedMap.put(4.0, -1.0);
    }

    @Override
    public void initialize() {
        m_asama = Asama.GERI_GIT;
        m_timer.reset();
        m_timer.start();
        hesaplaHiz(); // ilk okuma
    }

    private void hesaplaHiz() {
        if (m_vision.hasTarget()) {
            double dist = m_vision.getDistanceMeters();
            m_speed = m_speedMap.get(dist);
        } else {
            // Hedef yoksa güvenli default hız
            m_speed = -0.76;
        }
    }

    @Override
    public void execute() {
        switch (m_asama) {

            case GERI_GIT:
                // Robot geriye gider, shooter ısınır (OnMotor=0.0)
                m_drive.drive(GERI_HIZ, 0, 0, false);
                m_topSubsystem.setMotorSpeeds(0.0, m_speed, 1.0); 
                hesaplaHiz(); // mesafeyi güncelle
                if (m_timer.hasElapsed(GERI_GIT_SURE)) {
                    // 180 DERECE DÖNÜŞ İÇİN HAZIRLIK
                    m_targetHeading = m_drive.getHeading() - 180.0;
                    m_asama = Asama.DONUS;
                    m_timer.reset();
                }
                break;

            case DONUS:
                // Robot dururken sağa döner
                double currentHeading = m_drive.getHeading();
                double error = MathUtil.inputModulus(m_targetHeading - currentHeading, -180, 180);
                
                // Basit P kontrolü: kp=0.005
                double rotationOutput = MathUtil.clamp(error * 0.005, -0.4, 0.4);
                m_drive.drive(0, 0, rotationOutput, false);
                
                // Dönüş bitti mi?
                if (Math.abs(error) < DONUS_TOLERANS || m_timer.hasElapsed(MAX_DONUS_SURE)) {
                    m_asama = Asama.SPIN_UP;
                    m_timer.reset();
                }
                break;

            case SPIN_UP:
                // Robot durur, shooter tam hıza gelir
                m_drive.drive(0, 0, 0, false);
                m_topSubsystem.setMotorSpeeds(0.0, m_speed, 1.0);
                hesaplaHiz(); // son keskinleştirme
                if (m_timer.hasElapsed(SPIN_UP_SURE)) {
                    m_asama = Asama.ATES;
                    m_timer.reset();
                }
                break;

            case ATES:
                // Top fırlatılır (OnMotor=1.0)
                m_topSubsystem.setMotorSpeeds(1.0, m_speed, 1.0);
                if (m_timer.hasElapsed(ATES_SURE)) {
                    m_asama = Asama.BITTI;
                }
                break;

            case BITTI:
                break;
        }
    }

    @Override
    public boolean isFinished() {
        return m_asama == Asama.BITTI;
    }

    @Override
    public void end(boolean interrupted) {
        m_drive.drive(0, 0, 0, false);
        m_topSubsystem.setMotorSpeeds(0, 0, 0); // dur
    }
}
