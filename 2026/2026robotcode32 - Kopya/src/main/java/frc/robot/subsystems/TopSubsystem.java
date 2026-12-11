package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Constants.TopConstants;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.function.DoubleSupplier;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;

public class TopSubsystem extends SubsystemBase{
    private final SparkMax OnMotor =
        new SparkMax(
            TopConstants.OnMotorCanId,
            MotorType.kBrushless
        );

    private final SparkMax UstMotor2 =
        new SparkMax(
            TopConstants.Ustmotor2CanId,
            MotorType.kBrushless
        );

    private final SparkMax UstMotor =
        new SparkMax(
            TopConstants.UstMotorCanId,
            MotorType.kBrushless
        );
    private final SparkMax intakemotor =
        new SparkMax(
            TopConstants.IntakemotorCanId,
            MotorType.kBrushless
        );
        private final Spark Intakeindirme =
        new Spark(TopConstants.IntakeindirmePWM);

        private final Spark Intakeindirme2 =
        new Spark(TopConstants.Intakeindirme2PWM);

        // Limit switch'ler: basılmamış = false (devre açık), basılmış = true (devre kapalı)
        private final DigitalInput limitSwitch1 =
            new DigitalInput(TopConstants.LimitSwitch1DIOPort);
        private final DigitalInput limitSwitch2 =
            new DigitalInput(TopConstants.LimitSwitch2DIOPort);
        



    // Harita: Mesafe (metre) -> Motor Hızı (-1.0 ile 1.0 arası)
    // Bu noktaları gerçek testlerinize göre ayarlayın
    private final InterpolatingDoubleTreeMap m_distanceToSpeedMap = new InterpolatingDoubleTreeMap();

    public TopSubsystem() {
        // Örnek veri noktaları: 
        // 1.0 metre mesafe -> -0.76 hız
        // 2.0 metre mesafe -> -0.78 hız
        // 3.0 metre mesafe -> -0.9 hız
        // 4.0 metre mesafe -> -1.0 hız
        m_distanceToSpeedMap.put(1.0, -0.76);
        m_distanceToSpeedMap.put(2.0, -0.78);
        m_distanceToSpeedMap.put(3.0, -0.9);
        m_distanceToSpeedMap.put(4.0, -1.0);
    }

    /**
     * Herhangi bir limit switch'e basılıp basılmadığını döndürür.
     * true = en az bir switch basılı (sınıra ulaşıldı → dur)
     */
    public boolean isLimitReached() {
        return limitSwitch1.get() || limitSwitch2.get();
    }

    /** İlk limit switch durumunu döndürür. */
    public boolean getLimitSwitch1() {
        return limitSwitch1.get();
    }

    /** İkinci limit switch durumunu döndürür. */
    public boolean getLimitSwitch2() {
        return limitSwitch2.get();
    }

    public void setMotorSpeeds(double onHiz, double ustHiz, double Intakemotorhiz, double Usthiz2, double Intakeindirmehiz, double Intakeindirme2hiz) {
        OnMotor.set(onHiz);
        UstMotor.set(ustHiz);
        UstMotor2.set(Usthiz2);
        intakemotor.set(Intakemotorhiz);
        
        // İndirme yönünde (hız > 0) ise aşağı limit switch'e bak
        // Kaldırma yönünde (hız < 0) ise yukarı limit switch'e bak
        if (Intakeindirmehiz > 0 && limitSwitch2.get()) {
            Intakeindirme.set(0.0); // Aşağı limite ulaştı, dur
            Intakeindirme2.set(0.0);
        } else if (Intakeindirmehiz < 0 && limitSwitch1.get()) {
            Intakeindirme.set(0.0); // Yukarı limite ulaştı, dur
            Intakeindirme2.set(0.0);
        } else {
            Intakeindirme.set(Intakeindirmehiz);
            Intakeindirme2.set(Intakeindirme2hiz);
        }
    }

    /**
     * Verilen mesafe için InterpolatingDoubleTreeMap'ten motor hızını döndürür.
     * @param distanceMeters Hedefe olan mesafe (metre)
     * @return Hesaplanan motor hızı (-1.0 ile 1.0 arası)
     */
    public double getSpeedForDistance(double distanceMeters) {
        return m_distanceToSpeedMap.get(distanceMeters);
    }

    public Command firlatma(DoubleSupplier distanceSupplier) {
        return new SequentialCommandGroup(
            // distanceSupplier kullanarak mevcut mesafeyi alın, hızı hesaplayın
            new InstantCommand(() -> {
                double distance = distanceSupplier.getAsDouble();
                double calculatedSpeed = m_distanceToSpeedMap.get(distance);
                // Atıcıyı hesaplanan hızla başlatın, ancak OnMotor'u 0.0'da tutun
                setMotorSpeeds(0.0, calculatedSpeed, 0.5, -calculatedSpeed, -0.1, 0.1);
            }, this),

            new WaitCommand(0.3),

            // Topu atıcıya besleyin
            new InstantCommand(() -> {
                double distance = distanceSupplier.getAsDouble();
                double calculatedSpeed = m_distanceToSpeedMap.get(distance);
                setMotorSpeeds(1.0, calculatedSpeed, 0.5, -calculatedSpeed, -0.1, 0.1);
            }, this)
        );
    }

    public Command outtake() {
        return run(() -> setMotorSpeeds(-0.1, -0.1, 0.0, -0.1, 0.0, 0.0));
    }
    
    // Tuşa basılı tutulduğu sürece: kol aşağı iner + intake motorları çalışır
    // Aşağı limit switch (limitSwitch2) basılınca indirme motoru durur, intake devam eder
    public Command toplama() {
        return run(() -> {
            double indirmeHiz = limitSwitch2.get() ? 0.0 : 0.5;
            setMotorSpeeds(0.0, 0.0, 0.0, 0.0,0.0,0.0);
        });
    }
    public Command indirme() {
        return run(() -> {
            double indirmeHiz = limitSwitch2.get() ? 0.0 : 0.5;
            setMotorSpeeds(0.0, 0.0, 0.0, 0.0, -indirmeHiz,indirmeHiz);
        });
    }
    public Command kaldirma() {
        return run(() -> {
            double kaldirmahiz = limitSwitch1.get() ? 0.0 : 0.5;
            setMotorSpeeds(0.0, 0.0, 0.0, 0.0, kaldirmahiz,-kaldirmahiz);
        });
    }







    // Tuş bırakılınca: intake durur + indirme motoru ters döner (kol yukarı kalkar)
    // Yukarı limit switch (limitSwitch1) basılınca kalkma motoru da durur
    public Command dur() {
        return run(() -> {
            double kalkmaHiz = limitSwitch1.get() ? 0.0 : -1.0;
            OnMotor.stopMotor();
            UstMotor.stopMotor();
            UstMotor2.stopMotor();
            intakemotor.stopMotor();
            Intakeindirme.set(kalkmaHiz);
            Intakeindirme2.set(kalkmaHiz);
        });
    }
}
