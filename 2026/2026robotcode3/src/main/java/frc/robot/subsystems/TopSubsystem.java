package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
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
        private final Spark intakeindirme =
        new Spark(TopConstants.intakeindirmePWM);
        
        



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

    public void setMotorSpeeds(double onHiz, double ustHiz, double intakemotorhiz, double Usthiz2,double intakeindirmehiz) {
        OnMotor.set(onHiz);
        UstMotor.set(ustHiz);
        UstMotor2.set(Usthiz2);
        intakeindirme.set(intakeindirmehiz);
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
                setMotorSpeeds(0.0, -0.55, 1.0, 0.55,-0.5);
            }, this),

            new WaitCommand(0.3),

            // Topu atıcıya besleyin
            new InstantCommand(() -> {
                double distance = distanceSupplier.getAsDouble();
                double calculatedSpeed = m_distanceToSpeedMap.get(distance);
                setMotorSpeeds(1.0, -0.55, 1.0, 0.55, -0.5);
            }, this)
        );
    }

    public Command outtake() {
        return run(() -> setMotorSpeeds(-1.0, -1.0, 0.0, -1.0,0.0));
    }
    
    public Command toplama() {
        return run(() -> setMotorSpeeds(0.0, 0.0, 1.0, 0.0,1.0));
    }

    public Command dur() {
        return runOnce(() -> {
            OnMotor.stopMotor();
            UstMotor2.stopMotor();
            UstMotor.stopMotor();
            intakeindirme.stopMotor();
            intakemotor.stopMotor();
            
        });
    }
}
