package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.TopConstants;
import java.util.function.DoubleSupplier;

public class TopSubsystem extends SubsystemBase {

    private final SparkMax OnMotor = new SparkMax(TopConstants.OnMotorCanId, MotorType.kBrushless);
    private final SparkMax UstMotor2 = new SparkMax(TopConstants.Ustmotor2CanId, MotorType.kBrushless);
    private final SparkMax UstMotor = new SparkMax(TopConstants.UstMotorCanId, MotorType.kBrushless);
    private final SparkMax intakemotor = new SparkMax(TopConstants.intakemotorCanId, MotorType.kBrushless);

    private final SparkClosedLoopController m_shooterLoop;
    private final SparkClosedLoopController m_shooterLoop2;

    public TopSubsystem() {
        m_shooterLoop = UstMotor.getClosedLoopController();
        m_shooterLoop2 = UstMotor2.getClosedLoopController();

        // 1. Atıcı Motor Yapılandırması (Daha hızlı durması için kBrake yapıldı)
        SparkMaxConfig shooterConfig = new SparkMaxConfig();
        shooterConfig
            .smartCurrentLimit(40)
            .idleMode(IdleMode.kBrake);

        shooterConfig.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .p(TopConstants.kShooterP)
            .i(TopConstants.kShooterI)
            .d(TopConstants.kShooterD)
            .outputRange(TopConstants.kShooterMinOutput, TopConstants.kShooterMaxOutput);

        shooterConfig.closedLoop.feedForward
            .kV(TopConstants.kShooterFF);

        UstMotor.configure(shooterConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        // 2. Atıcı Motor Yapılandırması (Ters Yönlü)
        SparkMaxConfig shooterConfig2 = new SparkMaxConfig();
        shooterConfig2
            .apply(shooterConfig)
            .inverted(true);

        UstMotor2.configure(shooterConfig2, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        // Besleme ve Intake Motorları Güvenlik Ayarları
        SparkMaxConfig feederConfig = new SparkMaxConfig();
        feederConfig
            .smartCurrentLimit(30)
            .idleMode(IdleMode.kBrake);

        OnMotor.configure(feederConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        intakemotor.configure(feederConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    public void motorHiz(double hiz) {
        UstMotor.set(hiz);
        UstMotor2.set(hiz);
    }

    public void setMotorSpeeds(double onHiz, double ustHiz, double intakemotorhiz, double Usthiz2) {
        OnMotor.set(onHiz);
        UstMotor.set(ustHiz);
        UstMotor2.set(Usthiz2);
        intakemotor.set(intakemotorhiz);
    }

    public void setOnMotorSpeed(double speed) {
        OnMotor.set(speed);
    }

    public void setIntakeSpeed(double speed) {
        intakemotor.set(speed);
    }

    public void setShooterRPM(double targetRPM) {
        m_shooterLoop.setReference(targetRPM, ControlType.kVelocity);
        m_shooterLoop2.setReference(targetRPM, ControlType.kVelocity);
    }

    public double getRPMForDistance(double distanceMeters) {
        if (distanceMeters <= 2.0) {
            return distanceMeters * 600.0 + 2600.0;
        } else if (distanceMeters <= 4.0) {
            return distanceMeters * 625.0 + 2600.0;
        } else {
            return 1400.0;
        }
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Atıcı RPM", UstMotor.getEncoder().getVelocity());
    }

    public Command firlatma(DoubleSupplier distanceSupplier) {
        return Commands.sequence(
            runOnce(() -> {
                double distance = distanceSupplier.getAsDouble();
                if (distance > 0.0) {
                    setShooterRPM(getRPMForDistance(distance));
                } else {
                    setShooterRPM(0.0);
                }
                setIntakeSpeed(1.0);
                setOnMotorSpeed(0.0);
            }),
            Commands.waitSeconds(0.3),
            // Tuş bırakılana kadar kesintisiz çalışır, bırakıldığı salise durur
            run(() -> {
                double distance = distanceSupplier.getAsDouble();
                if (distance > 0.0) {
                    setShooterRPM(getRPMForDistance(distance));
                    setOnMotorSpeed(0.8);
                } else {
                    setShooterRPM(0.0);
                    setOnMotorSpeed(0.0);
                }
                setIntakeSpeed(1.0);
            })
        ).finallyDo(interrupted -> stop());
    }

    public Command sabitFirlatma(double guc) {
        return Commands.sequence(
            runOnce(() -> setMotorSpeeds(0.0, guc, 1.0, guc)),
            Commands.waitSeconds(0.4),
            // Tuş bırakılana kadar kesintisiz çalışır, bırakıldığı salise durur
            run(() -> setMotorSpeeds(1.0, guc, 1.0, guc))
        ).finallyDo(interrupted -> stop());
    }

    public Command OutShoot() {
        return run(() -> setMotorSpeeds(-0.4, 0.0, 0.0, -0.4))
            .finallyDo(interrupted -> stop());
    }

    public Command outtake() {
        return run(() -> {
            setShooterRPM(0.0);
            setMotorSpeeds(-0.5, 0.0, -0.5, 0.0);
        }).finallyDo(interrupted -> stop());
    }

    public Command toplama() {
        return run(() -> {
            setShooterRPM(0.0);
            setMotorSpeeds(0.0, 0.0, 1.0, 0.0);
        }).finallyDo(interrupted -> stop());
    }

    public void stop() {
        // Closed-loop referansını sıfırlayıp motorları anında frenler
        m_shooterLoop.setReference(0.0, ControlType.kDutyCycle);
        m_shooterLoop2.setReference(0.0, ControlType.kDutyCycle);
        OnMotor.stopMotor();
        UstMotor.stopMotor();
        UstMotor2.stopMotor();
        intakemotor.stopMotor();
    }

    public Command dur() {
        return runOnce(this::stop);
    }
}
