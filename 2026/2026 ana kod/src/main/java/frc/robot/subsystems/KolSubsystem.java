package frc.robot.subsystems;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.KolConstants;

public class KolSubsystem extends SubsystemBase {

    // Silecek kolu motoru – Spark (PWM) ile bağlı (her iki kol tek bir Spark'a bağlı)
    private final Spark silecekMotor = new Spark(KolConstants.silecekMotorPWM);
    private final DigitalInput silecekAltLimit = new DigitalInput(KolConstants.silecekAltLimitDIOPort);

    @Override
    public void periodic() {
        SmartDashboard.putBoolean("Silecek Alt Limit", silecekAltLimit.get());
    }

    // Sol Tetik − kol kapanmaya başlar (limit anahtarına basılana kadar)
    public Command kolindir() {
        return run(() -> {
            if (!silecekAltLimit.get()) {
                silecekMotor.set(0.3);
            } else {
                silecekMotor.set(0.0);
            }
        })
        .until(silecekAltLimit::get)
        .finallyDo(interrupted -> silecekMotor.set(0.0));
    }

    // Sağ Tetik − kol açılmaya başlar
    public Command kolkaldir() {
        return run(() -> silecekMotor.set(-0.7))
            .finallyDo(interrupted -> silecekMotor.set(0.0));
    }

    public Command dur() {
        return runOnce(() -> silecekMotor.set(0.0));
    }
}
