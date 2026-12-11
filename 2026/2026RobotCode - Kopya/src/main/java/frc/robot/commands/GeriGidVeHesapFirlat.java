package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.TopSubsystem;
import frc.robot.subsystems.VisionSubsystem;

/**
 * Robot geriye gider, Limelight ile hedef mesafesini okur,
 * ve hesaplanan hıza göre atış yapar.
 *
 * Aşamalar:
 *  1) GERI_GIT  — robot geriye gider, shooter ısınır, mesafe sürekli güncellenir
 *  2) SPIN_UP   — robot durur, shooter tam hıza gelir (son mesafe sabitlenir)
 *  3) ATES      — intake devreye girer, top atılır
 *  4) BITTI     — end() motora dur çeker
 */
public class GeriGidVeHesapFirlat extends Command {

    // ── Subsystem'ler ──────────────────────────────────────────────────────────
    private final DriveSubsystem m_drive;
    private final TopSubsystem m_topSubsystem;
    private final VisionSubsystem m_vision;

    // ── Zamanlayıcı ve hesaplanan hız ───────────────────────────────────
    private final Timer m_timer = new Timer();
    private double m_speed = 0.6; // Minimum hız

    // ── Aşama durumu (state machine) ───────────────────────────────────────────
    private enum Asama { GERI_GIT, SPIN_UP, ATES, BITTI }
    private Asama m_asama;

    // ── Süre sabitleri (saniye) ────────────────────────────────────────────────
    /** Geri gidilecek süre */
    private static final double GERI_GIT_SURE = 1.0;
    /** Shooter tam hıza gelme süresi */
    private static final double SPIN_UP_SURE  = 0.4;
    /** Intake (besleme) çalışma süresi */
    private static final double ATES_SURE     = 0.7;
    /** Geri gidiş hızı (−X = geriye) */
    private static final double GERI_HIZ      = -0.25;

    // ──────────────────────────────────────────────────────────────────────────

    public GeriGidVeHesapFirlat(DriveSubsystem drive,
                                  TopSubsystem topSubsystem,
                                  VisionSubsystem vision) {
        m_drive  = drive;
        m_topSubsystem = topSubsystem;
        m_vision = vision;
        addRequirements(drive, topSubsystem, vision);
    }

    // ── Komut başladığında ─────────────────────────────────────────────────────
    @Override
    public void initialize() {
        m_asama = Asama.GERI_GIT;
        m_timer.reset();
        m_timer.start();
        hesaplaHiz(); // ilk mesafe okuması
    }

    // ── Mesafe → Hız dönüşümü ──────────────────────────────────────────
    /**
     * Limelight'tan anlık mesafeyi okur ve doğrusal formülle hız hesaplar.
     * Hedef görünmüyorsa son geçerli değer korunur.
     */
    private void hesaplaHiz() {
        double dist = m_vision.getDistanceMeters();
        if (m_vision.hasTarget()) {
            double raw = 0.5 + (dist * 0.05);
            m_speed = Math.max(0.6, Math.min(1.0, raw));
        }
    }

    // ── Her döngüde çalışan mantık ────────────────────────────────────────────
    @Override
    public void execute() {
        switch (m_asama) {

            case GERI_GIT:
                // Robot geriye gider, shooter hesaplanan hız ile döner
                m_drive.drive(GERI_HIZ, 0, 0, false);
                m_topSubsystem.setMotorSpeeds(0.0, m_speed, 1.0); 
                hesaplaHiz();          // mesafeyi güncelle
                if (m_timer.hasElapsed(GERI_GIT_SURE)) {
                    m_asama = Asama.SPIN_UP;
                    m_timer.reset();
                }
                break;

            case SPIN_UP:
                // Robot durur, shooter tam hıza gelir; mesafe son kez sabitlenir
                m_drive.drive(0, 0, 0, false);
                m_topSubsystem.setMotorSpeeds(0.0, m_speed, 1.0);
                hesaplaHiz();
                if (m_timer.hasElapsed(SPIN_UP_SURE)) {
                    m_asama = Asama.ATES;
                    m_timer.reset();
                }
                break;

            case ATES:
                // Intake devreye girer → top fırlar. Kasıtlı olarak doğrudan fırlatma metodu çağırıyoruz.
                m_topSubsystem.setMotorSpeeds(1.0, m_speed, 1.0);
                if (m_timer.hasElapsed(ATES_SURE)) {
                    m_asama = Asama.BITTI;
                }
                break;

            case BITTI:
                // isFinished() true döndürür, end() çağrılır
                break;
        }
    }

    // ── Bitti mi? ─────────────────────────────────────────────────────────────
    @Override
    public boolean isFinished() {
        return m_asama == Asama.BITTI;
    }

    // ── Komut bittiğinde veya iptal edildiğinde ───────────────────────────────
    @Override
    public void end(boolean interrupted) {
        m_drive.drive(0, 0, 0, false);
        m_topSubsystem.setMotorSpeeds(0, 0, 0);
    }
}
