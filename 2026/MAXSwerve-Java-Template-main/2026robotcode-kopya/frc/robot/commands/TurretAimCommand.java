package frc.robot.commands;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.SOTMConstants;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.VisionSubsystem;
import java.util.function.DoubleSupplier;

/**
 * TurretAimCommand: Robotun şasisini (swerve) hedefe döndürerek sanal turret
 * görevi görür.
 * SOTM (Shooting on the Move) mantığı ile robot hızını kompanse eder.
 */
public class TurretAimCommand extends Command {
    private final DriveSubsystem m_drive;
    private final VisionSubsystem m_vision;
    private final DoubleSupplier m_xSpeed;
    private final DoubleSupplier m_ySpeed;
    private final PIDController m_aimPid;

    public TurretAimCommand(DriveSubsystem drive, VisionSubsystem vision, DoubleSupplier xSpeed,
            DoubleSupplier ySpeed) {
        m_drive = drive;
        m_vision = vision;
        m_xSpeed = xSpeed;
        m_ySpeed = ySpeed;

        m_aimPid = new PIDController(SOTMConstants.kAimP, SOTMConstants.kAimI, SOTMConstants.kAimD);
        m_aimPid.enableContinuousInput(-180, 180);
        m_aimPid.setTolerance(1.0);

        addRequirements(m_drive);
    }

    @Override
    public void execute() {
        Pose2d robotPose = m_drive.getPose();
        ChassisSpeeds robotSpeeds = m_drive.getRobotRelativeSpeeds();

        // Saha koordinatlarında robot hızı
        Rotation2d robotRot = robotPose.getRotation();
        double vxField = robotSpeeds.vxMetersPerSecond * robotRot.getCos()
                - robotSpeeds.vyMetersPerSecond * robotRot.getSin();
        double vyField = robotSpeeds.vxMetersPerSecond * robotRot.getSin()
                + robotSpeeds.vyMetersPerSecond * robotRot.getCos();

        Translation2d robotPos = robotPose.getTranslation();
        Translation2d targetPos = FieldConstants.kHubLocation;

        // Mesafe ve Uçuş Süresi (TOF)
        double mesafe = targetPos.getDistance(robotPos);
        double tof = mesafe / SOTMConstants.kBallSpeedMps;

        // SOTM Telafisi (Robot hareketi kadar hedefi ters yöne kaydır)
        Translation2d telafi = new Translation2d(vxField * tof, vyField * tof);
        Translation2d etkinHedef = targetPos.minus(telafi);

        // Hedef Açısı (Saha koordinatlarında)
        Rotation2d hedefAcisi = etkinHedef.minus(robotPos).getAngle();

        // PID Dönüş Çıktısı (Robotun mevcut açısı ile hedef açısı arasındaki farkı
        // kapatır)
        double rotOutput = m_aimPid.calculate(robotRot.getDegrees(), hedefAcisi.getDegrees());

        // Sürücü girdileri (hareket) ile otomatik rotasyonu birleştirip sür
        m_drive.drive(m_xSpeed.getAsDouble(), m_ySpeed.getAsDouble(), rotOutput, true);
    }

    @Override
    public void end(boolean interrupted) {
        m_drive.drive(0, 0, 0, true);
    }
}
