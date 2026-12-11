// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.OIConstants;
import frc.robot.commands.MesafeFirlat;
import frc.robot.commands.MesafeTopla;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.KitlemeSubsystem;
import frc.robot.subsystems.KolSubsystem;
import frc.robot.subsystems.TopSubsystem;
import frc.robot.subsystems.VisionSubsystem;

public class RobotContainer {

    private final DriveSubsystem m_robotDrive;
    private final TopSubsystem topSubsystem;
    private final KolSubsystem kolSubsystem;
    private final KitlemeSubsystem kitlemeSubsystem;
    private final VisionSubsystem visionSubsystem;
    private final SendableChooser<Command> autoChooser;

    private final boolean m_fieldRelative = true;

    private final CommandXboxController controller =
        new CommandXboxController(OIConstants.kDriverControllerPort);
    private final CommandXboxController controller2 =
        new CommandXboxController(OIConstants.kSupportControllerPort);

    public RobotContainer() {
        topSubsystem = new TopSubsystem();
        kolSubsystem = new KolSubsystem();
        kitlemeSubsystem = new KitlemeSubsystem();
        visionSubsystem = new VisionSubsystem();

        NamedCommands.registerCommand("MesafeFirlat", new MesafeFirlat(topSubsystem));
        NamedCommands.registerCommand("MesafeTopla", new MesafeTopla(topSubsystem, kolSubsystem));

        m_robotDrive = new DriveSubsystem();

        configureBindings();
        visionSubsystem.setDriveSubsystem(m_robotDrive);

        autoChooser = AutoBuilder.buildAutoChooser();
        SmartDashboard.putData("Otonomlar :", autoChooser);
    }

    private void configureBindings() {
        // WPILib Standart Saha Eksenleri: İleri/Geri = -getLeftY(), Sağ/Sol = -getLeftX()
        m_robotDrive.setDefaultCommand(
            new RunCommand(
                () -> m_robotDrive.drive(
                    -MathUtil.applyDeadband(controller.getLeftY() * 0.6, OIConstants.kDriveDeadband),
                    -MathUtil.applyDeadband(controller.getLeftX() * 0.6, OIConstants.kDriveDeadband),
                    -MathUtil.applyDeadband(controller.getRightX() * 0.7, OIConstants.kDriveDeadband),
                    m_fieldRelative
                ),
                m_robotDrive
            )
        );

        // XBOX SOL JOYSTICK BUTONU: Basıldığında gyro sıfırlanır
        controller.leftStick().onTrue(m_robotDrive.sifirla());

        // Fuel Sistemi
        controller.leftBumper()
            .whileTrue(topSubsystem.firlatma(visionSubsystem::getDistanceMeters))
            .onFalse(topSubsystem.dur());

        controller.rightBumper()
            .whileTrue(topSubsystem.toplama())
            .onFalse(topSubsystem.dur());

        // Silecek Kolu Kontrolü
        controller.rightTrigger(0.2).onTrue(kolSubsystem.kolkaldir());
        controller.leftTrigger(0.2).onTrue(kolSubsystem.kolindir());

        // Manuel Sabit Atış
        controller.povDown()
            .whileTrue(topSubsystem.sabitFirlatma(0.6))
            .onFalse(topSubsystem.dur());

        // X Tuşu: Yanal (Strafe) Kitleme
        controller.x().whileTrue(
            new RunCommand(
                () -> m_robotDrive.drive(
                    -MathUtil.applyDeadband(controller.getLeftY() * 0.6, OIConstants.kDriveDeadband),
                    kitlemeSubsystem.getStrafeOutput(),
                    -MathUtil.applyDeadband(controller.getRightX() * 0.7, OIConstants.kDriveDeadband),
                    m_fieldRelative
                ),
                m_robotDrive
            )
        );

        // B Tuşu: AprilTag Otomatik Dönüş Kilidi
        controller.b().whileTrue(
            new RunCommand(
                () -> m_robotDrive.drive(
                    -MathUtil.applyDeadband(controller.getLeftY() * 0.6, OIConstants.kDriveDeadband),
                    -MathUtil.applyDeadband(controller.getLeftX() * 0.6, OIConstants.kDriveDeadband),
                    kitlemeSubsystem.getRotationOutput(),
                    m_fieldRelative
                ),
                m_robotDrive
            )
        );

        // Y Tuşu: Ters Atış / Tıkanıklık Açma
        controller.y()
            .whileTrue(topSubsystem.OutShoot())
            .onFalse(topSubsystem.dur());

        SmartDashboard.putBoolean("Drive/FieldRelative", m_fieldRelative);
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}
