package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Constants.TopConstants;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.function.DoubleSupplier;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.FeedbackSensor;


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

    private final SparkClosedLoopController m_shooterLoop;
    private final SparkClosedLoopController m_shooterLoop2;

    // Uzaklık aralıklarına göre RPM değerleri (if-else mantığı için)

    public TopSubsystem() {

        m_shooterLoop = UstMotor.getClosedLoopController();
        m_shooterLoop2 = UstMotor2.getClosedLoopController();


        SparkMaxConfig shooterConfig = new SparkMaxConfig();
        shooterConfig
            .smartCurrentLimit(40)
            .idleMode(com.revrobotics.spark.config.SparkBaseConfig.IdleMode.kBrake);
        
        shooterConfig.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .p(TopConstants.kShooterP)
            .i(TopConstants.kShooterI)
            .d(TopConstants.kShooterD)
            .velocityFF(TopConstants.kShooterFF)
            .outputRange(TopConstants.kShooterMinOutput, TopConstants.kShooterMaxOutput);

        UstMotor.configure(shooterConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        
        // 2nd motor configuration (inverted)
        shooterConfig.inverted(true);
        UstMotor2.configure(shooterConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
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


    /**
     * Verilen mesafe için RPM değerini döndürür (If-else mantığı).
     * @param distanceMeters Hedefe olan mesafe (metre)
     * @return Hesaplanan motor RPM
     */
    public double getRPMForDistance(double distanceMeters) {
        
        if (distanceMeters <= 2) {
            return distanceMeters   *600 + 2600;
        } 
        else if (distanceMeters <= 4){
            return distanceMeters*625 + 2600;
        }
        else{
            return 1400.0;
        }
        /* 
        if (distanceMeters <= 1.4) {
            return 3360.0; // 1.2 metreden fırlatma
        } else if (distanceMeters <= 1.5) {
            return 3540.0; // 1.5 metreden fırlatma
        }
        else if (distanceMeters <= 1.6) {
            return 3690.0; // 1.5 metreden fırlatma
        }
        else if (distanceMeters <= 1.7) {
            return 3750.0; // 1.5 metreden fırlatma
        }
        else if (distanceMeters <= 1.8) {
            return 3800.0; // 1.5 metreden fırlatma
        }
        else if (distanceMeters <= 1.9) {
            return 3890.0; // 1.5 metreden fırlatma
        }else if (distanceMeters <= 2.0) {
            return 3960.0; // 2.0 metreden fırlatma
        }
        else if (distanceMeters <= 2.1) {
            return 4000.0; // 2.0 metreden fırlatma
        }
        else if (distanceMeters <= 2.2) {
            return 4030.0; // 2.0 metreden fırlatma
        } else if (distanceMeters <= 2.3) {
            return 4060.0; // 2.0 metreden fırlatma
        } else if (distanceMeters <= 2.4) {
            return 4150.0; // 2.4 metreden fırlatma 
        }
        else if (distanceMeters <= 2.5) {
            return 4235.0; // 2.5 metreden fırlatma
        }
         else if (distanceMeters <= 2.6) {
            return 4310.0; // 3.0 metreden fırlatma
        }
        else if (distanceMeters <= 2.7) {
            return 4330.0; // 3.0 metreden fırlatma
        }
        else if (distanceMeters <= 2.8) {
            return 4350.0; // 3.0 metreden fırlatma
        }
        else if (distanceMeters <= 2.9) {
            return 4395.0; // 3.0 metreden fırlatma
        }
        else if (distanceMeters <= 3.0) {
            return 4460.0; // 3.0 metreden fırlatma
        }
        else if (distanceMeters <= 4) {
            return 4360.0; // 3.0 metreden fırlatma
        }
         else {
            return 1400.0; // 3.0 metreden fazla fırlatma
        }*/
    }
    @Override
    public void periodic(){
        SmartDashboard.putNumber("Atıcı RPM",UstMotor.getEncoder().getVelocity());
    }

    public Command firlatma(DoubleSupplier distanceSupplier) {
        return new SequentialCommandGroup(
            new InstantCommand(() -> {
                double distance = distanceSupplier.getAsDouble();
                if (distance > 0.0) {
                    double targetRPM = getRPMForDistance(distance);
                    setShooterRPM(targetRPM);
                } else {
                   setShooterRPM(0.0);
                }
                setIntakeSpeed(1.0);
                setOnMotorSpeed(0.0);
            }, this),

            new WaitCommand(0.3),

            new InstantCommand(() -> {
                double distance = distanceSupplier.getAsDouble();
                if(distance > 0.0)
                OnMotor.set(0.8);
            }, this)
        );
    }

    public Command sabitFirlatma(double guc) {
        return new SequentialCommandGroup(
            new InstantCommand(() -> {
                setMotorSpeeds(0.0, 0.57, 1.0, 0.57);
            }, this),
            new WaitCommand(0.4),
            new InstantCommand(() -> {
                setMotorSpeeds(1.0, 0.57, 1.0, 0.57);
            }, this)
        );
    }

    public Command OutShoot(){
        return run(() -> {
            setMotorSpeeds(-0.4, 0, 0, -0.4);

        });
    }

    public Command outtake() {
        return run(() -> {
            setShooterRPM(0.0);
            setMotorSpeeds(-0.0, -0.0, -0.0, -0.0);
        });
    }
    
    public Command toplama() {
        return run(() -> {
            setShooterRPM(0.0);
            setMotorSpeeds(0.0, 0.0, 0.72, 0.0);
        });
    }

    public void stop() {
        setShooterRPM(0.0);
        OnMotor.stopMotor();
        UstMotor.stopMotor();
        UstMotor2.stopMotor();
        intakemotor.stopMotor();
    }

    public Command dur() {
        return run(this::stop);
    }
   /*  public Command arttirma(){
        return run(() ->{
            TopConstants.supportKol
        });
    }*/
}
