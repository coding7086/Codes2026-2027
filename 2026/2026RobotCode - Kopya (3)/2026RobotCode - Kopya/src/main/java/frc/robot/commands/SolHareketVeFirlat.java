package frc.robot.commands;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.TopSubsystem;
import frc.robot.subsystems.VisionSubsystem;

/**
 * Otonom: "3. bölge" path'ini takip eder (sola gider),
 * hedefe ulaşınca geriye gider, AprilTag mesafesini okur
 * ve hesaplanan RPM'e göre atar.
 */
public class SolHareketVeFirlat extends SequentialCommandGroup {

    public SolHareketVeFirlat(DriveSubsystem drive,
                               TopSubsystem   top,
                               VisionSubsystem vision) {
        try {
            addCommands(
                // 1. PathPlanner ile "3. bölge" yolunu takip et (sola git)
                AutoBuilder.followPath(PathPlannerPath.fromPathFile("3. bölge")),

                /* 
                 * 2. Geri git ve hedefe olan mesafeyi ölç.
                 * Hesaplanan RPM (duty cycle) ile otomatik firlat.
                 * Formül: 0.06 * mesafe + 0.40
                 */
                new GeriGidVeHesapFirlat(drive, top, vision)
            );
        } catch (Exception e) {
            e.printStackTrace();
        }
    }
}
