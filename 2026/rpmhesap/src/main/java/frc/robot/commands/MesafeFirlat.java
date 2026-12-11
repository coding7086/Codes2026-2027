package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.Commands;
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
public class MesafeFirlat extends SequentialCommandGroup {

    public MesafeFirlat(TopSubsystem topSubsystem, VisionSubsystem visionSubsystem) {
        addRequirements(topSubsystem);

        addCommands(
            Commands.sequence(
                new InstantCommand(() -> {
                    double distance = visionSubsystem.getDistanceMeters();
                    if (distance <= 0.0) {
                        topSubsystem.setShooterRPM(3500); 
                    } else {
                        double targetRPM = topSubsystem.getRPMForDistance(distance);
                        topSubsystem.setShooterRPM(targetRPM);
                    }
                    topSubsystem.setOnMotorSpeed(0.0);
                    topSubsystem.setIntakeSpeed(1.0);
                }, topSubsystem),

                new WaitCommand(0.8),

                new InstantCommand(() -> {
                    double distance = visionSubsystem.getDistanceMeters();
                    if (distance > 0.0) {
                        double targetRPM = topSubsystem.getRPMForDistance(distance);
                        topSubsystem.setShooterRPM(targetRPM);
                    }
                    topSubsystem.setOnMotorSpeed(0.8);
                }, topSubsystem),

                new WaitCommand(5.0)
            ).finallyDo((interrupted) -> topSubsystem.stop())
        );
    }
}
