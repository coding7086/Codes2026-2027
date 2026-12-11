package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.TopSubsystem;
import frc.robot.subsystems.VisionSubsystem;

/**
 * Robot geriye gider, Limelight ile AprilTag mesafesini okur,
 * ve hesaplanan duty cycle'a göre atış yapar.
 *
 * Aşamalar:
 *  1) GERI_GIT  — robot geriye gider, üst motor ısınır, mesafe sürekli güncellenir
 *  2) SPIN_UP   — robot durur, üst motor tam hıza gelir (son mesafe sabitlenir)
 *  3) ATES      — ön motor (besleme) devreye girer, top atılır
 *  4) BITTI     — end() motora dur çeker
 */
public class GeriGidVeHesapFirlat extends Command {

    // ── Subsystem'ler ──────────────────────────────────────────────────────────
    private final DriveSubsystem m_drive;
    private final TopSubsystem   m_top;
    private final VisionSubsystem m_vision;

    // ── Zamanlayıcı ve hesaplanan duty cycle ───────────────────────────────────
    private final Timer m_timer = new Timer();
    private double m_duty = ShooterConstants.kMinDuty;

    // ── Aşama durumu (state machine) ───────────────────────────────────────────
    private enum Asama { GERI_GIT, SPIN_UP, ATES, BITTI }
    private Asama m_asama;

    // ── Süre sabitleri (saniye) ────────────────────────────────────────────────
    /** Geri gidilecek süre */
    private static final double GERI_GIT_SURE = 1.0;
    /** Üst motorun tam hıza gelme süresi */
    private static final double SPIN_UP_SURE  = 0.4;
    /** Ön motorun (besleme) çalışma süresi */
    private static final double ATES_SURE     = 0.7;
    /** Geri gidiş hızı (−X = geriye) */
    private static final double GERI_HIZ      = -0.25;

    // ──────────────────────────────────────────────────────────────────────────

    public GeriGidVeHesapFirlat(DriveSubsystem drive,
                                  TopSubsystem   top,
                                  VisionSubsystem vision) {
        m_drive  = drive;
        m_top    = top;
        m_vision = vision;
        addRequirements(drive, top);
    }

    // ── Komut başladığında ─────────────────────────────────────────────────────
    @Override
    public void initialize() {
        m_asama = Asama.GERI_GIT;
        m_timer.reset();
        m_timer.start();
        hesaplaDuty(); // ilk mesafe okuması
    }

    // ── Mesafe → duty cycle dönüşümü ──────────────────────────────────────────
    /**
     * Limelight'tan anlık mesafeyi okur ve doğrusal formülle duty cycle hesaplar.
     *   duty = kSlope × mesafe(m) + kIntercept
     * Sonra [kMinDuty, kMaxDuty] aralığına kısıtlar.
     * Hedef görünmüyorsa son geçerli değer korunur.
     */
    private void hesaplaDuty() {
        double dist = m_vision.getDistanceMeters();
        if (dist > 0) {
            double raw = ShooterConstants.kSlope * dist + ShooterConstants.kIntercept;
            m_duty = MathUtil.clamp(raw, ShooterConstants.kMinDuty, ShooterConstants.kMaxDuty);
        }
    }

    // ── Her döngüde çalışan mantık ────────────────────────────────────────────
    @Override
    public void execute() {
        switch (m_asama) {

            case GERI_GIT:
                // Robot geriye gider, üst motor hesaplanan duty ile döner
                m_drive.drive(GERI_HIZ, 0, 0, false);
                m_top.run(0, -m_duty);  // sadece üst motor (Ön=0)
                hesaplaDuty();          // mesafeyi güncelle
                if (m_timer.hasElapsed(GERI_GIT_SURE)) {
                    m_asama = Asama.SPIN_UP;
                    m_timer.reset();
                }
                break;

            case SPIN_UP:
                // Robot durur, üst motor tam hıza gelir; mesafe son kez sabitlenir
                m_drive.drive(0, 0, 0, false);
                m_top.run(0, -m_duty);
                hesaplaDuty();
                if (m_timer.hasElapsed(SPIN_UP_SURE)) {
                    m_asama = Asama.ATES;
                    m_timer.reset();
                }
                break;

            case ATES:
                // Ön motor (besleme) devreye girer → top fırlar
                m_top.run(0.8, -m_duty);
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
        m_top.dur();
    }
}
