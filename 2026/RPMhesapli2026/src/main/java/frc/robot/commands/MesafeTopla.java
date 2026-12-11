package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.TopSubsystem;
import frc.robot.subsystems.KolSubsystem;
/**
 * Önce kol alt limit switch'e inene kadar iner, 
 * ardından 5 saniye boyunca toplama yapar.
 */
import edu.wpi.first.wpilibj2.command.Commands;

public class MesafeTopla extends SequentialCommandGroup {

    public MesafeTopla(TopSubsystem topSubsystem, KolSubsystem kolSubsystem) {
        addRequirements(topSubsystem, kolSubsystem);

        addCommands(
            // 1. Önce kol alt limite inene kadar indir
            kolSubsystem.Kolindir().until(kolSubsystem::isKolAltta),

            // 2. Kol indi, şimdi toplama başlat (5 sn)
            Commands.sequence(
                new InstantCommand(() -> topSubsystem.setMotorSpeeds(-1.0, -0.7, -1.0, 0.0), topSubsystem),
                new WaitCommand(5.0)
            ).finallyDo(() -> topSubsystem.setMotorSpeeds(0.0, 0.0, 0.0, 0.0))
        );
    }
}

