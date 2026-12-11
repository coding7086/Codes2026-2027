package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.KolSubsystem;
import frc.robot.subsystems.TopSubsystem;
import frc.robot.subsystems.VisionSubsystem;

/**
 * Mesafeye gore RPM hesaplayip 5 saniye boyunca firlatan komut.
 *
 * Sira:
 *  1. VisionSubsystem'den anlik mesafeyi oku.
 *  2. Mesafe varsa RPM hesapla, yoksa %80 güçle fırlat.
 *  3. Ust motoru (atici) baslatir, on motor durur.
 *  4. 0.3 saniye isinma bekle.
 *  5. On motoru da calistir -> top firlat.
 *  6. 5 saniye calismayi devam ettir.
 *  7. Tum motorlari durdur.
 */

import edu.wpi.first.wpilibj2.command.Commands;

// public class MesafeFirlat extends SequentialCommandGroup {
//     private final VisionSubsystem visionSubsystem;

//     public MesafeFirlat(TopSubsystem topSubsystem) {
//         visionSubsystem = new VisionSubsystem();
//         addRequirements(topSubsystem);

//         addCommands(
//             Commands.runOnce(() -> topSubsystem.firlatma(visionSubsystem::getDistanceMeters), topSubsystem),
//             new WaitCommand(8),
//             Commands.runOnce(() -> topSubsystem.setShooterRPM(0), topSubsystem)
//         );
//     }
// }


public class MesafeFirlat extends SequentialCommandGroup {

    public MesafeFirlat(TopSubsystem topSubsystem) {
        addRequirements(topSubsystem);

        addCommands(
            Commands.runOnce(() -> topSubsystem.motorHiz(0.65), topSubsystem),
            new WaitCommand(0.5),
            Commands.runOnce(() -> topSubsystem.setOnMotorSpeed(1), topSubsystem),
            new WaitCommand(5),
            Commands.runOnce(() -> topSubsystem.setOnMotorSpeed(0), topSubsystem),
            Commands.runOnce(() -> topSubsystem.motorHiz(0), topSubsystem)
        );
    }
}
