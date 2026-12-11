package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.KolSubsystem;
import frc.robot.subsystems.TopSubsystem;
import frc.robot.Constants.KolConstants;

/**
 * 5 saniye boyunca toplama yapan komut.
 * TopSubsystem'in standart toplama hizlarini kullanir.
 */
import edu.wpi.first.wpilibj2.command.Commands;

public class KolKaldir extends SequentialCommandGroup {

    public KolKaldir(TopSubsystem topSubsystem, KolSubsystem kolSubsystem) {
        addRequirements(topSubsystem, kolSubsystem);

        addCommands(
            Commands.parallel(
                kolSubsystem.kolkaldir()
            )
        );
    }
}
