// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Configs.MAXSwerveModule;
import frc.robot.Constants.OIConstants;
import frc.robot.subsystems.DogrulamaSubsystem;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.TopSubsystem;
import frc.robot.subsystems.KitlemeSubsystem;
import frc.robot.subsystems.VisionSubsystem;
import frc.robot.commands.DriveAimCommand;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import frc.robot.commands.GeriGidVeHesapFirlat;
import frc.robot.commands.OtonomTopla;
import frc.robot.commands.TurretAimCommand;
import frc.robot.commands.OtonomMesafeFirlat;

public class RobotContainer {

        private final DriveSubsystem m_robotDrive;
        private final TopSubsystem topSubsystem;
        private final MAXSwerveModule maxSwerveModule = new MAXSwerveModule();
        private final DogrulamaSubsystem dogrulamaSubsystem = new DogrulamaSubsystem();
        private final KitlemeSubsystem kitlemeSubsystem = new KitlemeSubsystem();
        private final VisionSubsystem visionSubsystem;
        private final SendableChooser<Command> autoChooser; // Pathplanner Smartdashboard Otonom Seçici.

        CommandXboxController controller = new CommandXboxController(OIConstants.kDriverControllerPort);
        XboxController degerController = new XboxController(OIConstants.kDriverControllerPort);

        public RobotContainer() {
                // 1. ADIM: Bağımsız subsystem'leri oluştur
                topSubsystem = new TopSubsystem();
                visionSubsystem = new VisionSubsystem();

                // 2. ADIM: NamedCommands kaydını her şeyden önce (DriveSubsystem ve
                // AutoBuilder'dan önce) yap
                NamedCommands.registerCommand("GeriGidVeHesapFirlat",
                                new GeriGidVeHesapFirlat(null, topSubsystem, visionSubsystem) // Geçici null, aşağıda
                                                                                              // set edilecek
                );

                // 3. ADIM: DriveSubsystem'i (AutoBuilder'ı tetikler) şimdi oluştur
                m_robotDrive = new DriveSubsystem();

                // 4. ADIM: Komutun düzgün çalışması için drive referansını güncelle (opsiyonel
                // ama güvenli)
                // Not: GeriGidVeHesapFirlat içinde drive referansını field initializer'dan
                // aldığımız için
                // kaydı tekrar doğru // PathPlanner için Komutları Kaydet
                NamedCommands.registerCommand("GeriGidVeHesapFirlat",
                                new GeriGidVeHesapFirlat(m_robotDrive, topSubsystem, visionSubsystem));
                NamedCommands.registerCommand("OtonomTopla", new OtonomTopla(topSubsystem));
                NamedCommands.registerCommand("OtonomMesafeFirlat",
                                new OtonomMesafeFirlat(topSubsystem, visionSubsystem));

                configureButtonBindings();
                visionSubsystem.setDriveSubsystem(m_robotDrive);

                autoChooser = AutoBuilder.buildAutoChooser();
                SmartDashboard.putData("Otonomlar :", autoChooser);

                m_robotDrive.setDefaultCommand(
                                new RunCommand(
                                                () -> {

                                                        double xSpeed = -MathUtil.applyDeadband(
                                                                        controller.getLeftY() * 0.6,
                                                                        OIConstants.kDriveDeadband);

                                                        double ySpeed;

                                                        // KİTLEME AKTİF Mİ?
                                                        if (controller.a().getAsBoolean()) {
                                                                ySpeed = -kitlemeSubsystem.getStrafeOutput();

                                                        } else {
                                                                ySpeed = -MathUtil.applyDeadband(
                                                                                controller.getLeftX() * 0.6,
                                                                                OIConstants.kDriveDeadband);
                                                        }

                                                        double rot = -MathUtil.applyDeadband(
                                                                        controller.getRightX() * 0.5,
                                                                        OIConstants.kDriveDeadband);

                                                        m_robotDrive.drive(
                                                                        xSpeed,
                                                                        ySpeed,
                                                                        rot,
                                                                        true);

                                                },
                                                m_robotDrive));

        }

        private void configureButtonBindings() { // RPM BURDA!!!!
                /*
                 * new JoystickButton(degerController,
                 * XboxController.Button.kY.value).whileTrue(new RunCommand(() ->
                 * topSubsystem.setShooterRPM(5000), topSubsystem))
                 * .onFalse(new InstantCommand(() -> topSubsystem.setShooterRPM(0),
                 * topSubsystem));
                 */

                // Fuel Sistemi
                controller.leftBumper().onTrue(topSubsystem.firlatma(visionSubsystem::getDistanceMeters))
                                .onFalse(topSubsystem.dur());
                controller.rightBumper().onTrue(topSubsystem.toplama()).onFalse(topSubsystem.dur());
                controller.rightTrigger().whileTrue(topSubsystem.outtake()).onFalse(topSubsystem.dur());
                // B TUSU – AprilTag Aim Lock
                controller.b().whileTrue(
                                new RunCommand(
                                                () -> m_robotDrive.drive(
                                                                -MathUtil.applyDeadband(controller.getLeftY(),
                                                                                OIConstants.kDriveDeadband),
                                                                -MathUtil.applyDeadband(controller.getLeftX(),
                                                                                OIConstants.kDriveDeadband),
                                                                kitlemeSubsystem.getStrafeOutput(),
                                                                true),
                                                m_robotDrive));

                controller.leftStick().onTrue(m_robotDrive.sifirla());
                // limelight kitleme

                // Left Trigger - Otomatik Nişan ve Hareket Halinde Atış (SOTM)
                controller.leftTrigger().whileTrue(new TurretAimCommand(
                                m_robotDrive,
                                visionSubsystem,
                                () -> -MathUtil.applyDeadband(controller.getLeftY() * 0.6, OIConstants.kDriveDeadband),
                                () -> -MathUtil.applyDeadband(controller.getLeftX() * 0.6,
                                                OIConstants.kDriveDeadband)));

        }

        public Command getAutonomousCommand() {
                return autoChooser.getSelected();
        }

}
