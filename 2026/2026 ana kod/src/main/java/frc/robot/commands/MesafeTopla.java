package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.KolSubsystem;
import frc.robot.subsystems.TopSubsystem;

/**
 * Silecek kolunu indirirken aynı anda toplama (intake) motorunu çalıştıran komut.
 */
public class MesafeTopla extends SequentialCommandGroup {

    public MesafeTopla(TopSubsystem topSubsystem, KolSubsystem kolSubsystem) {
        addRequirements(topSubsystem, kolSubsystem);

        addCommands(
            Commands.deadline(
                kolSubsystem.kolindir(),
                Commands.run(() -> topSubsystem.setMotorSpeeds(0.0, 0.0, 0.72, 0.0), topSubsystem)
            ).finallyDo(interrupted -> topSubsystem.stop())
        );
    }
}
