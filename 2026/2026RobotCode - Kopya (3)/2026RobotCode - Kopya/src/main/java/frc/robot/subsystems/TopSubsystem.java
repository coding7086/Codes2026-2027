package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.TopConstants;

public class TopSubsystem extends SubsystemBase {

    private final SparkMax OnMotor =
        new SparkMax(
            TopConstants.OnMotorCanId,
            MotorType.kBrushless
        );

    private final SparkMax UstMotor =
        new SparkMax(
            TopConstants.UstMotorCanId,
            MotorType.kBrushless
        );

    private volatile boolean firlatmaAktif = false;

    public TopSubsystem() {}

    public void run(double Onhiz, double Usthiz) {
        OnMotor.set(Onhiz);
        UstMotor.set(Usthiz);
    }

    /** Fırlatma: üst motor hemen başlar, 0.3 sn sonra ön motor başlar */
    public void firlatma() {
        firlatmaAktif = true;
        UstMotor.set(-0.8); // Üst motor hemen başlar

        new Thread(() -> {
            Timer.delay(0.3); // 0.3 saniye bekle
            if (firlatmaAktif) {
                OnMotor.set(0.8); // Ön motor başlar
            }
        }).start();
    }

    public void toplama() {
        OnMotor.set(-0.8);
        UstMotor.set(-0.5);
    }

    public void outtake() {
        OnMotor.set(0.5);
        UstMotor.set(0.5);
    }

    public void dur() {
        firlatmaAktif = false;
        OnMotor.stopMotor();
        UstMotor.stopMotor();
    }
}
