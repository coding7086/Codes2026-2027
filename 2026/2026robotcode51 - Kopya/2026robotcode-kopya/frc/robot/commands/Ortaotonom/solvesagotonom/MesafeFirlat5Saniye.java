package frc.robot.commands.Ortaotonom.solvesagotonom;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.TopSubsystem;
import frc.robot.subsystems.VisionSubsystem;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;

public class MesafeFirlat5Saniye extends Command {

    private final TopSubsystem m_topSubsystem;
    private final VisionSubsystem m_vision;

    private final Timer m_timer = new Timer();
    private double m_speed = -0.76; 

    private enum Asama { SPIN_UP, ATES, BITTI }
    private Asama m_asama;

    // Süreler
    private static final double SPIN_UP_SURE  = 0.5;
    private static final double TOPLAM_SURE   = 5.0;

    private final InterpolatingDoubleTreeMap m_speedMap = new InterpolatingDoubleTreeMap();

    public MesafeFirlat5Saniye(TopSubsystem topSubsystem, VisionSubsystem vision) {
        m_topSubsystem = topSubsystem;
        m_vision = vision;
        addRequirements(topSubsystem);
        
        // Mesafe (metre) -> Motor Hızı
        m_speedMap.put(1.0, -0.76);
        m_speedMap.put(2.0, -0.78);
        m_speedMap.put(3.0, -0.9);
        m_speedMap.put(4.0, -1.0);
    }

    @Override
    public void initialize() {
        m_vision.setTargetingPipeline(true); // Nişan alma pipeline'ına geç
        m_asama = Asama.SPIN_UP;
        m_timer.reset();
        m_timer.start();
        hesaplaHiz(); // İlk okuma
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
        // Sürekli mesafe bazlı hız hesabı yap
        hesaplaHiz(); 

        switch (m_asama) {
            case SPIN_UP:
                // Shooter tam hıza gelir (sadece üst motor dönüyor)
                m_topSubsystem.setMotorSpeeds(0.0, m_speed, 1.0);
                if (m_timer.hasElapsed(SPIN_UP_SURE)) {
                    m_asama = Asama.ATES;
                }
                break;

            case ATES:
                // Top fırlatılır (OnMotor da devreye giriyor)
                m_topSubsystem.setMotorSpeeds(1.0, m_speed, 1.0);
                if (m_timer.hasElapsed(TOPLAM_SURE)) {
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
        m_topSubsystem.setMotorSpeeds(0, 0, 0); // Motorları durdur
        m_vision.setTargetingPipeline(false);   // Normal pipeline'a geri dön
    }
}
