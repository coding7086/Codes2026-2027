package frc.robot;

import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.ModuleConstants;

public final class Configs {
    public static final class MAXSwerveModule {
        public static final SparkMaxConfig drivingConfig = new SparkMaxConfig();
        public static final SparkMaxConfig turningConfig = new SparkMaxConfig();

        static {
            // Modül sabitlerini kullanarak dönüşüm çarpanlarını ve feedforward kazancını hesapla
            double drivingFactor = ModuleConstants.kWheelDiameterMeters * Math.PI
                    / ModuleConstants.kDrivingMotorReduction;
            double turningFactor = 2 * Math.PI;
            double drivingVelocityFeedForward = 1 / ModuleConstants.kDriveWheelFreeSpeedRps;

            drivingConfig
                    .idleMode(IdleMode.kBrake)
                    .smartCurrentLimit(50);
            drivingConfig.encoder
                    .positionConversionFactor(drivingFactor) // metre
                    .velocityConversionFactor(drivingFactor / 60.0); // metre/saniye
            drivingConfig.closedLoop
                    .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                    .pid(0.04, 0, 0.0)
                    .outputRange(-1, 1);
            // REVLib 2026: velocityFF yerine feedForward.kV kullanılıyor
            drivingConfig.closedLoop.feedForward
                    .kV(drivingVelocityFeedForward);

            turningConfig
                    .idleMode(IdleMode.kBrake)
                    .smartCurrentLimit(20);
            turningConfig.absoluteEncoder
                    // MAXSwerve modülünde çıkış mili direksiyon motorunun tersi yönde döndüğü için ters çevrilir
                    .inverted(true)
                    .positionConversionFactor(turningFactor) // radyan
                    .velocityConversionFactor(turningFactor / 60.0); // radyan/saniye
            turningConfig.closedLoop
                    .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
                    .pid(1, 0, 0)
                    .outputRange(-1, 1)
                    // 350 dereceden 10 dereceye geçerken en kısa yoldan (0 üzerinden) dönmeyi sağlar
                    .positionWrappingEnabled(true)
                    .positionWrappingInputRange(0, turningFactor);
        }
    }
}
