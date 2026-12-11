package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.TopSubsystem;

/**
 * 5 saniye boyunca toplama yapan komut.
 * TopSubsystem'in standart toplama hizlarini kullanir.
 */
import edu.wpi.first.wpilibj2.command.Commands;

public class MesafeTopla extends SequentialCommandGroup {

    public MesafeTopla(TopSubsystem topSubsystem) {

        addCommands(
            Commands.sequence(
                // Toplamayi basla
                new InstantCommand(() -> topSubsystem.setMotorSpeeds(-1.0, -0.7, -1.0, 0.0, 1.0, 1.0), topSubsystem),

                // 5 saniye topla
                new WaitCommand(5.0)
            ).finallyDo(() -> topSubsystem.setMotorSpeeds(0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        );
    }
}
