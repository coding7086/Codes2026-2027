package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import frc.robot.Constants.DriveConstants;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.PnomatiksSubsystem;

public class RobotContainer {
  private final DriveSubsystem m_robotSurus = new DriveSubsystem();
  private final PnomatiksSubsystem m_pnomatik = new PnomatiksSubsystem();
  private final ElevatorSubsystem m_asansor = new ElevatorSubsystem();

  private final XboxController m_surucuKumandasi =
      new XboxController(DriveConstants.kSurucuKumandaPort);

  private final SlewRateLimiter m_solLimiter = new SlewRateLimiter(DriveConstants.kSlewRate);
  private final SlewRateLimiter m_sagLimiter = new SlewRateLimiter(DriveConstants.kSlewRate);

  private boolean m_tekJoystikModu = false;

  private double db(double deger) {
    return MathUtil.applyDeadband(deger, DriveConstants.kDeadband);
  }

  public RobotContainer() {
    configureDriving();
    configureButtons();
  }

  private void configureDriving() {
    m_robotSurus.setDefaultCommand(
        new RunCommand(
            () -> {
              double sol;
              double sag;

              if (m_tekJoystikModu) {
                double ileri = db(-m_surucuKumandasi.getLeftY());
                double donus = db(m_surucuKumandasi.getRightX());

                sol = MathUtil.clamp(ileri + Math.max(donus, 0.0), -1.0, 1.0);
                sag = MathUtil.clamp(ileri + Math.max(-donus, 0.0), -1.0, 1.0);
              } else {
                sol = db(-m_surucuKumandasi.getLeftY());
                sag = db(-m_surucuKumandasi.getRightY());
              }

              SmartDashboard.putBoolean("Tek Joystik Modu", m_tekJoystikModu);

              m_robotSurus.tankDrive(m_solLimiter.calculate(sol), m_sagLimiter.calculate(sag));
            },
            m_robotSurus));
  }

  private void configureButtons() {
    // Sol joystiğe basınca sürüş modunu değiştir
    new JoystickButton(m_surucuKumandasi, XboxController.Button.kLeftStick.value)
        .onTrue(new InstantCommand(() -> m_tekJoystikModu = !m_tekJoystikModu));

    // A tuşu acil durum
    new JoystickButton(m_surucuKumandasi, XboxController.Button.kA.value)
        .whileTrue(
            new RunCommand(
                () -> {
                  m_robotSurus.stopMotors();
                  m_asansor.durdur();
                  resetLimiters();
                },
                m_robotSurus,
                m_asansor));

    // Pnömatik kontrolleri
    new JoystickButton(m_surucuKumandasi, XboxController.Button.kRightBumper.value)
        .onTrue(m_pnomatik.uzatKomutu());

    new JoystickButton(m_surucuKumandasi, XboxController.Button.kLeftBumper.value)
        .onTrue(m_pnomatik.cekKomutu());

    // Asansör kontrolleri (Subsystem içi komutlar)
    new JoystickButton(m_surucuKumandasi, XboxController.Button.kY.value)
        .onTrue(m_asansor.YukariKomutu());

    new JoystickButton(m_surucuKumandasi, XboxController.Button.kX.value)
        .onTrue(m_asansor.AsagiKomutu());

    new JoystickButton(m_surucuKumandasi, XboxController.Button.kB.value)
        .onTrue(new InstantCommand(() -> m_asansor.durdur(), m_asansor));
  }

  public void resetLimiters() {
    m_solLimiter.reset(0.0);
    m_sagLimiter.reset(0.0);
  }

  public void resetDriveMode() {
    m_tekJoystikModu = false;
  }

  public DriveSubsystem getDriveSubsystem() {
    return m_robotSurus;
  }
}
