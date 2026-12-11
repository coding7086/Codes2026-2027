package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.TopSubsystem;

/**
 * Otonomda atıcı motorları ısıtıp 5 saniye boyunca top fırlatan komut.
 */
public class MesafeFirlat extends SequentialCommandGroup {

    public MesafeFirlat(TopSubsystem topSubsystem) {
        addRequirements(topSubsystem);

        addCommands(
            Commands.runOnce(() -> topSubsystem.motorHiz(0.65), topSubsystem),
            Commands.waitSeconds(0.5),
            Commands.runOnce(() -> topSubsystem.setOnMotorSpeed(1.0), topSubsystem),
            Commands.waitSeconds(5.0),
            Commands.runOnce(topSubsystem::stop, topSubsystem)
        );
    }
}
