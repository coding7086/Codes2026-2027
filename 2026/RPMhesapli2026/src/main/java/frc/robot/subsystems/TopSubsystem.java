package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Constants.TopConstants;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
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
            TopConstants.intakemotorCanId,
            MotorType.kBrushless
        );

    // Harita: Mesafe (metre) -> Motor Hızı (-1.0 ile 1.0 arası)
    // Bu noktaları gerçek testlerinize göre ayarlayın
    private final InterpolatingDoubleTreeMap m_distanceToSpeedMap = new InterpolatingDoubleTreeMap();

    public TopSubsystem() {
        // Örnek veri noktaları: 
        // 1.0 metre mesafe -> -0.76 hız
        // 1.30 metre mesafe -> -0.76 hız
        // 1.60 metre mesafe -> -0.76 hız
        // 1.90 metre mesafe -> -0.76 hız
        // 2.0 metre mesafe -> -0.78 hız
        // 2.30 metre mesafe -> -0.78 hız
        // 2.60 metre mesafe -> -0.78 hız
        // 2.90 metre mesafe -> -0.78 hız
        // 3.0 metre mesafe -> -0.9 hız
        // 3.30 metre mesafe -> -0.9 hız
        // 3.60 metre mesafe -> -0.9 hız
        // 3.90 metre mesafe -> -0.9 hız
        // 4.0 metre mesafe -> -1.0 hız
        m_distanceToSpeedMap.put(1.0, -0.685);
        m_distanceToSpeedMap.put(1.10, -0.685);
        m_distanceToSpeedMap.put(1.20, -0.685);
        m_distanceToSpeedMap.put(1.30, -0.685);
        m_distanceToSpeedMap.put(1.40, -0.685);
        m_distanceToSpeedMap.put(1.50, -0.685);
        m_distanceToSpeedMap.put(1.60, -0.685);
        m_distanceToSpeedMap.put(1.70, -0.685);
        m_distanceToSpeedMap.put(1.80, -0.72);
        m_distanceToSpeedMap.put(1.90, -0.72);
        m_distanceToSpeedMap.put(2.0, -0.762);
        m_distanceToSpeedMap.put(2.10, -0.766);
        m_distanceToSpeedMap.put(2.20, -0.769);
        m_distanceToSpeedMap.put(2.30, -0.767);
        m_distanceToSpeedMap.put(2.40, -0.768);
        m_distanceToSpeedMap.put(2.50, -0.7782);
        /*m_distanceToSpeedMap.put(2.60, -0.787672);
        m_distanceToSpeedMap.put(2.70, -0.87);
        m_distanceToSpeedMap.put(2.80, -0.88);
        m_distanceToSpeedMap.put(2.90, -0.89);
        m_distanceToSpeedMap.put(3.0, -0.9);
        m_distanceToSpeedMap.put(3.10, -0.9);
        m_distanceToSpeedMap.put(3.20, -0.9);
        m_distanceToSpeedMap.put(3.30, -0.91);
        m_distanceToSpeedMap.put(3.40, -0.923);
        m_distanceToSpeedMap.put(3.50, -0.95);
        m_distanceToSpeedMap.put(3.60, -0.96);
        m_distanceToSpeedMap.put(3.70, -0.97);
        m_distanceToSpeedMap.put(3.80, -0.98);
        m_distanceToSpeedMap.put(3.90, -0.99);
        m_distanceToSpeedMap.put(4.0, -1.0); */
    }

    public void setMotorSpeeds(double onHiz, double ustHiz, double intakemotorhiz, double Usthiz2) {
        OnMotor.set(onHiz);
        UstMotor.set(ustHiz);
        UstMotor2.set(Usthiz2);
        intakemotor.set(intakemotorhiz);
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
                setMotorSpeeds(0.0, -calculatedSpeed, 0.0, calculatedSpeed);
            }, this),

            new WaitCommand(0.5),

            // Topu atıcıya besleyin
            new InstantCommand(() -> {
                double distance = distanceSupplier.getAsDouble();
                double calculatedSpeed = m_distanceToSpeedMap.get(distance);
                setMotorSpeeds(0.6, -calculatedSpeed, 0.0, calculatedSpeed);
            }, this)
        );
    }

    public Command outtake() {
        return run(() -> setMotorSpeeds(-0.0, -0.0, -0.0, -0.0));
    }
    
    public Command toplama() {
        return run(() -> setMotorSpeeds(0.0, 0.0, 0.6, 0.0));
    }

    public Command dur() {
        return run(() -> {
            OnMotor.stopMotor();
            UstMotor.stopMotor();
            UstMotor2.stopMotor();
            intakemotor.stopMotor();
        });
    }
}
