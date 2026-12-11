package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import frc.robot.Constants.OIConstants;
import frc.robot.DriveSubsystem;

public class RobotContainer {
  private final DriveSubsystem m_robotDrive = new DriveSubsystem();
  private final XboxController m_driverController =
      new XboxController(OIConstants.kDriverControllerPort);

  public RobotContainer() {
    configureButtonBindings();

    m_robotDrive.setDefaultCommand(
        new RunCommand(
            () -> m_robotDrive.drive(
                -MathUtil.applyDeadband(m_driverController.getLeftY()*0.6, OIConstants.kDriveDeadband),
                -MathUtil.applyDeadband(m_driverController.getLeftX()*0.6, OIConstants.kDriveDeadband),
                -MathUtil.applyDeadband(m_driverController.getRightX()*0.6, OIConstants.kDriveDeadband),
                true),
            m_robotDrive));
  }

  private void configureButtonBindings() {
    // R1 (sağ bumper): tekerlekleri X'e kilitle
    new JoystickButton(m_driverController, XboxController.Button.kRightBumper.value)
        .whileTrue(new RunCommand(m_robotDrive::setX, m_robotDrive));
    // Start: gyro sıfırla
    new JoystickButton(m_driverController, XboxController.Button.kStart.value)
        .onTrue(new RunCommand(m_robotDrive::zeroHeading, m_robotDrive).withTimeout(0.02));
  }
}
