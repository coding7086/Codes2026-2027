package frc.robot.commands.Ortaotonom;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.TopSubsystem;

/**
 * PathPlanner sürüşüne müdahale etmeyecek "Sadece Toplama" (Intake) komutu.
 * DriveSubsystem'i "require" ETMEDİĞİ için PathPlanner aynı anda hem sürebilir hem de bu komutu çalıştırabilir.
 */
public class OtonomTopla extends Command {

    private final TopSubsystem m_topSubsystem;
    private final Timer m_timer = new Timer();
    
    // Toplamanın ne kadar süreceği (Saniye). 
    // Sensörünüz yoksa toplamanın belirli bir süre açık kalıp kapanması gerekir.
    private static final double TOPLAMA_SURESI = 3.0; 

    public OtonomTopla(TopSubsystem topSubsystem) {
        m_topSubsystem = topSubsystem;
        // DİKKAT: DriveSubsystem buraya EKLENMEMELİDİR!
        addRequirements(topSubsystem);
    }

    @Override
    public void initialize() {
        m_timer.reset();
        m_timer.start();
    }

    @Override
    public void execute() {
        // topSubsystem.toplama() ile aynı değerler (-1.0, -0.7, -1.0)
        m_topSubsystem.setMotorSpeeds(-1.0, -0.7, -1.0);
    }

    @Override
    public boolean isFinished() {
        // 3 saniye sonra kendi kendine dursun
        return m_timer.hasElapsed(TOPLAMA_SURESI);
    }

    @Override
    public void end(boolean interrupted) {
        m_topSubsystem.setMotorSpeeds(0, 0, 0);
    }
}
