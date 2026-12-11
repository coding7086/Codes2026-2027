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
 *  2. TopSubsystem'in InterpolatingDoubleTreeMap haritasindan hizi al.
 *  3. Ust motoru (atici) hesaplanan hizla baslatir, on motor durur.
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
                // 1. On motor dursun, ust motor mesafeye gore hiz alsın (isinma)
                new InstantCommand(() -> {
                    double distance = visionSubsystem.getDistanceMeters();
                    // Mesafe 0 ise (hedef gorunmuyor) varsayilan orta mesafe al
                    if (distance <= 0.0) distance = 2.0;
                    double speed = topSubsystem.getSpeedForDistance(distance);
                    topSubsystem.setMotorSpeeds(0.0, speed, 1.0, 0.0, speed, speed);
                }, topSubsystem),

                // 2. Aticinin hiz almasi icin kisa bekle
                new WaitCommand(0.3),

                // 3. On motoru da calistir -> topu besle
                new InstantCommand(() -> {
                    double distance = visionSubsystem.getDistanceMeters();
                    if (distance <= 0.0) distance = 2.0;
                    double speed = topSubsystem.getSpeedForDistance(distance);
                    topSubsystem.setMotorSpeeds(1.0, speed, 1.0, 0.0, speed, speed);
                }, topSubsystem),

                // 4. 5 saniye boyunca firlatmaya devam et
                new WaitCommand(5.0)
            ).finallyDo(() -> topSubsystem.setMotorSpeeds(0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        );
    }
}
