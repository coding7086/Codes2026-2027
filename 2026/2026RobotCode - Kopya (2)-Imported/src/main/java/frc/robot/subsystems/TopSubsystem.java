package frc.robot.subsystems;



import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.TopConstants;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj2.command.Command;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkBase.PersistMode;     
import java.util.function.DoubleSupplier;








public class TopSubsystem extends SubsystemBase{
    private final SparkMax UstMotor =
        new SparkMax(1, MotorType.kBrushless);

    private final SparkMax OnMotor =
        new SparkMax(2, MotorType.kBrushless);
    
    private final Spark intakeindirme =
        new Spark(TopConstants.intakeindirme1PWM);

    private final Spark intakeindirme2 =
        new Spark(TopConstants.intakeindirme2PWM);

    //private final RelativeEncoder encoder;
    //private final SparkClosedLoopController pid;

    
    public TopSubsystem(){
        //encoder = UstMotor.getEncoder();
        //pid = UstMotor.getClosedLoopController();

        /*SparkMaxConfig config = new SparkMaxConfig();

        config.closedLoop
            .pid(0.00015, 0.0, 0.0, ClosedLoopSlot.kSlot0);
            config.closedLoop.velocityFF(0.00018);;

        // Slot 0 kullanıyoruz
        UstMotor.configure(
            config,
            SparkMax.ResetMode.kResetSafeParameters,
            SparkMax.PersistMode.kPersistParameters
        );

        // İkinci motor follower
        /*SparkMaxConfig followerConfig = new SparkMaxConfig();
        followerConfig.follow(UstMotor, true);
        
        OnMotor.configure(
            followerConfig,
            ResetMode.kResetSafeParameters,
            PersistMode.kPersistParameters
);*/
        
        
    }
    /*public void setShooterRPM(double rpm) {
        pid.setReference(rpm, ControlType.kVelocity);   
    }/* /* */
    

    public void run(double Onhiz, double Usthiz, double intakeindirme1hiz, double intakeindirme2hiz){
        OnMotor.set(Onhiz);
        UstMotor.set(Usthiz);
        intakeindirme.set(intakeindirme1hiz);
        intakeindirme2.set(intakeindirme2hiz);
        

    }
    public Command firlatma() {
        return run(() -> run(1.0, -1.0, 0.0, 0.0 ));
    }

    public Command outtake() {
        return run(() -> run(0.8, 0.8 , 0.0, 0.0));
    }
    
    public Command toplama() {
        return run(() -> run(-0.1, -0.7 , 0.0, 0.0));
    }
    public Command intakeindir() {
        return run(() -> run(0.0, 0.0, 0.1, -0.1 ));
    }
    public Command intakekaldir() {
        return run(() -> run(0.0, 0.0, -0.1, 0.1 ));
    }

    public Command dur() {
        return run(() -> {
            OnMotor.stopMotor();
            UstMotor.stopMotor();
            intakeindirme.stopMotor();
            intakeindirme2.stopMotor();
        });
    }
    }

