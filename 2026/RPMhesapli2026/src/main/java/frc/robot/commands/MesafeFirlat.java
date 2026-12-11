package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.TopSubsystem;
import frc.robot.subsystems.VisionSubsystem;
import frc.robot.subsystems.KolSubsystem;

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
 *  8. Kol tamamen kapanir (ust limite kadar).
 *  9. Alt limit'e degmeden cok kisa acilir, tekrar kapanir.
 */
public class MesafeFirlat extends SequentialCommandGroup {

    public MesafeFirlat(TopSubsystem topSubsystem, VisionSubsystem visionSubsystem, KolSubsystem kolSubsystem) {
        addRequirements(topSubsystem, kolSubsystem);

        addCommands(
            Commands.sequence(
                // 1. On motor dursun, ust motor mesafeye gore hiz alsın (isinma)
                new InstantCommand(() -> {
                    double distance = visionSubsystem.getDistanceMeters();
                    double speed = topSubsystem.getSpeedForDistance(distance);
                    // Atici motorlari birbirine ters yonde dondurmek icin speed ve -speed kullaniyoruz
                    // Isinma asamasinda OnMotor'u 0 tutuyoruz
                    topSubsystem.setMotorSpeeds(0.0, speed, 0.0, -speed);
                }, topSubsystem),

                // 2. Aticinin hiz almasi icin kisa bekle
                new WaitCommand(0.3),

                // 3. On motoru da calistir -> topu besle
                new InstantCommand(() -> {
                    double distance = visionSubsystem.getDistanceMeters();
                    double speed = topSubsystem.getSpeedForDistance(distance);
                    // Atici motorlar donmeye devam ederken besleme iceren motorlari (OnMotor ve Intake) calistir
                    topSubsystem.setMotorSpeeds(1.0, speed, 1.0, -speed);
                }, topSubsystem),

                // 4. 5 saniye boyunca firlatmaya devam et
                new WaitCommand(5.0)
            ).finallyDo(() -> topSubsystem.setMotorSpeeds(0.0, 0.0, 0.0, 0.0)),

            // 5. Kol tamamen kapansin (ust limit switch'e kadar)
            kolSubsystem.KolKaldir()
                .until(kolSubsystem::isKolUste),

            // 6. Alt limit'e degmeden cok kisa acilma (0.12 sn) 
            kolSubsystem.Kolindir()
                .withTimeout(0.12),

            // 7. Tekrar kapansin
            kolSubsystem.KolKaldir()
                .until(kolSubsystem::isKolUste)
        );
    }
}
