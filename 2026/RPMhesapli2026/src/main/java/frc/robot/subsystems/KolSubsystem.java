package frc.robot.subsystems;

import edu.wpi.first.wpilibj.motorcontrol.Spark;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Constants.KolConstants;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.function.DoubleSupplier;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;


public class KolSubsystem extends SubsystemBase{

    // Silecek motorları – Tek bir Spark (PWM) ile bağlı
    private final Spark silecekMotor = new Spark(KolConstants.silecekMotorPWM); 

    // Silecek kolu limit switch'leri
    private final DigitalInput silecekAltLimit = new DigitalInput(KolConstants.silecekAltLimitDIOPort); // kol kapanırken basar
    private final DigitalInput silecekUstLimit  = new DigitalInput(KolConstants.silecekUstLimitDIOPort);  // kol inerken basar

    // kol indir
    public Command Kolindir() {
        return runEnd(
            () -> {
                // NC (Normally Closed) mantığı: Switch basılı değilse (false ise) çalış
                if (!silecekAltLimit.get()) silecekMotor.set(KolConstants.kKolinisPower);
                else silecekMotor.stopMotor();
            },
            () -> silecekMotor.stopMotor()
        );
    }

    // kol kaldır
    public Command KolKaldir() {
        return runEnd(
            () -> {
                // NC (Normally Closed) mantığı: Switch basılı değilse (false ise) çalış
                if (!silecekUstLimit.get()) silecekMotor.set(-KolConstants.kKolKalkisPower);
                else silecekMotor.stopMotor();
            },
            () -> silecekMotor.stopMotor()
        );
    }

    // Sağ kol indir (Tek Spark olduğu için aynı motoru sürer)
    public Command Kolindir2() {
        return Kolindir();
    }

    // Sağ kol kaldır (Tek Spark olduğu için aynı motoru sürer)
    public Command KolKaldir2() {
        return KolKaldir();
    } 

    // Kol alt limit switch durumunu dondurur (true = is basildi/indi)
    public boolean isKolAltta() {
        return silecekAltLimit.get();
    }

    // Kol ust limit switch durumunu dondurur (true = is basildi/kapandi)
    public boolean isKolUste() {
        return silecekUstLimit.get();
    }

    @Override
    public void periodic() {
        // Switch durumlarını dashboard'da gösterir (NC mantığı: true = basıldı)
        SmartDashboard.putBoolean("Alt Limit (Inme)", silecekAltLimit.get());
        SmartDashboard.putBoolean("Ust Limit (Kalkma)", silecekUstLimit.get());
        SmartDashboard.putNumber("Kol Motor Gucu", silecekMotor.get());
    }
}
