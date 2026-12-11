package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.subsystems.DriveSubsystem;

public class RobotContainer {
  private final DriveSubsystem m_robotDrive = new DriveSubsystem();
  private final CommandXboxController m_driver =
      new CommandXboxController(OIConstants.kDriverControllerPort);

  private final SendableChooser<Command> m_autoChooser = new SendableChooser<>();
  private boolean m_fieldRelative = true;

  public RobotContainer() {
    configureBindings();
    configureAutos(); // Eksik olan otonom konfigürasyon metodu eklendi
  }

  private void configureBindings() {
    // Varsayılan komut: Yön çarpanı (Ön/Arka değişimi) entegre edilmiş Xbox sürüşü
    m_robotDrive.setDefaultCommand(
        new RunCommand(
            () -> m_robotDrive.drive(
                MathUtil.applyDeadband(-m_driver.getLeftY()*0.6, OIConstants.kDriveDeadband),
                MathUtil.applyDeadband(-m_driver.getLeftX()*0.6, OIConstants.kDriveDeadband),
                MathUtil.applyDeadband(-m_driver.getRightX()*0.6, OIConstants.kDriveDeadband),
                m_fieldRelative),
            m_robotDrive));

    // XBOX SOL JOYSTICK BUTONU: Basıldığında cayro (gyro) sıfırlanır
    m_driver.leftStick().onTrue(Commands.runOnce(m_robotDrive::zeroHeading, m_robotDrive));
   
    SmartDashboard.putBoolean("Drive/FieldRelative", m_fieldRelative);
  }

  private void configureAutos() {
    m_autoChooser.setDefaultOption("Hiçbir şey yapma", Commands.none());
    m_autoChooser.addOption("Düz git", Commands.run(
            () -> m_robotDrive.drive(AutoConstants.kAutoDriveSpeed, 0, 0, false), m_robotDrive)
        .withTimeout(AutoConstants.kAutoDriveTimeSeconds)
        .andThen(Commands.runOnce(m_robotDrive::stop, m_robotDrive)));
    SmartDashboard.putData("Auto Chooser", m_autoChooser);
  }

  public Command getAutonomousCommand() {
    return m_autoChooser.getSelected();
  }

  public DriveSubsystem getDriveSubsystem() {
    return m_robotDrive;
  }
}
