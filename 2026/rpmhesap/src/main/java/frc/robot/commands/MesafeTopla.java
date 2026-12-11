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

public class MesafeTopla extends SequentialCommandGroup {

    public MesafeTopla(TopSubsystem topSubsystem, KolSubsystem kolSubsystem) {
        addRequirements(topSubsystem, kolSubsystem);

        addCommands(
            Commands.parallel(
                kolSubsystem.kolindir(),
                new InstantCommand(() -> topSubsystem.setMotorSpeeds(0.0, 0.0, 0.72, 0.0), topSubsystem)
            )
        );
    }
}
