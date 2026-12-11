package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.KolSubsystem;

/**
 * Silecek kolunu yukarı kaldıran komut.
 */
public class KolKaldir extends SequentialCommandGroup {

    public KolKaldir(KolSubsystem kolSubsystem) {
        addRequirements(kolSubsystem);

        addCommands(
            kolSubsystem.kolkaldir()
        );
    }
}
