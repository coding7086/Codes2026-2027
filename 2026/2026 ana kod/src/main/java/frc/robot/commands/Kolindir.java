package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.KolSubsystem;

/**
 * Silecek kolunu alt limit anahtarına değene kadar indiren komut.
 */
public class Kolindir extends SequentialCommandGroup {

    public Kolindir(KolSubsystem kolSubsystem) {
        addRequirements(kolSubsystem);

        addCommands(
            kolSubsystem.kolindir()
        );
    }
}
