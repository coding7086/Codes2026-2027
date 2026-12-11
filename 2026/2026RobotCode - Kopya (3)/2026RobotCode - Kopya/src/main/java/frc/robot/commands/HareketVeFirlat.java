package frc.robot.commands;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.TopSubsystem;
import frc.robot.subsystems.VisionSubsystem;

/**
 * Otonom: "1.bölge" path'ini takip eder,
 * hedefe ulaşınca geriye gider, AprilTag mesafesini okur
 * ve hesaplanan RPM'e göre atar.
 */
public class HareketVeFirlat extends SequentialCommandGroup {

    public HareketVeFirlat(DriveSubsystem drive,
                            TopSubsystem   top,
                            VisionSubsystem vision) {
        try {
            addCommands(
                // 1. PathPlanner ile "1.bölge" yolunu takip et
                AutoBuilder.followPath(PathPlannerPath.fromPathFile("1.bölge")),

                /* 
                 * 2. Geri git ve hedefe olan mesafeyi ölç.
                 * Hesaplanan RPM (duty cycle) ile otomatik fırlat.
                 * Formül: 0.06 * mesafe + 0.40
                 */
                new GeriGidVeHesapFirlat(drive, top, vision)
            );
        } catch (Exception e) {
            e.printStackTrace();
        }
    }
}
