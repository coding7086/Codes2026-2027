package frc.robot.subsystems;

import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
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


public class KolSubsystem extends SubsystemBase{

        // Silecek kolu motoru – Spark (PWM) ile bağlı (her iki kol tek bir Spark'a bağlı)
        private final Spark silecekMotor  = new Spark(KolConstants.silecekMotorPWM);

        private final DigitalInput silecekAltLimit = new DigitalInput(KolConstants.silecekAltLimitDIOPort);

        private boolean altLimitGoruldu = false;

        private final Timer kolTimer = new Timer();
    
        // Sağ tetik − kol açılmaya başlar.
       
        @Override
        public void periodic(){
            SmartDashboard.putBoolean("Silecek Alt Limit", silecekAltLimit.get());
        }
        
    
        // Sol Tetik − kol kapanmaya başlar.
        // public Command kolindir() {
        //     return run(() -> { 
        //         if(!silecekAltLimit.get() == true) {
        //             silecekMotor.set(0.3);
        //         } else {
        //             silecekMotor.set(0.0);
        //         }
        // }) .until(() -> silecekAltLimit.get())
        //    .andThen(dur());
    // }

        public Command kolindir() {
            return runOnce(() -> {
                altLimitGoruldu = false;
                kolTimer.reset();
                kolTimer.start();
            })
            .andThen(run(() -> {

            // Limit henüz görülmediyse
                if (!altLimitGoruldu && kolTimer.get() < 2.0) {

                    silecekMotor.set(0.3);

                    if (silecekAltLimit.get()) {
                        altLimitGoruldu = true;
                    }

                } else {
                        // Limit bir kere görüldü → sürekli bastır
                    silecekMotor.set(0.15);
                }

            }));
        }

        

        public Command kolkaldir() {
            return run(() -> {
                silecekMotor.set(-0.7);
            });
        }
        public Command dur(){
            return runOnce(()-> silecekMotor.set(0));
        }

}