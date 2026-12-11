// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.OIConstants;
import frc.robot.commands.GeriGidVeHesapFirlat;
import frc.robot.commands.HareketVeFirlat;
import frc.robot.commands.SolHareketVeFirlat;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.TopSubsystem;
import frc.robot.subsystems.VisionSubsystem;
import edu.wpi.first.wpilibj2.command.Command; 
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;


public class RobotContainer {

  private final DriveSubsystem m_robotDrive = new DriveSubsystem();

  private final SendableChooser<Command> autoChooser; // Pathplanner Smartdashboard Otonom Seçici.


  // Subsystem Tanımlamaları
  private final TopSubsystem topSubsystem;
  private final VisionSubsystem visionSubsystem = new VisionSubsystem();


  CommandXboxController controller = new CommandXboxController(OIConstants.kDriverControllerPort); 
  XboxController degerController = new XboxController(OIConstants.kDriverControllerPort);

  public RobotContainer() {

    // Subsystemler 
    topSubsystem = new TopSubsystem();

    // PathPlanner NamedCommands kaydı (autoChooser'dan ÖNCE olmalı)
    NamedCommands.registerCommand("Firlatma", Commands.runOnce(() -> topSubsystem.firlatma(), topSubsystem));
    NamedCommands.registerCommand("Dur", Commands.runOnce(() -> topSubsystem.dur(), topSubsystem));
    NamedCommands.registerCommand("GeriGidVeHesapFirlat",
        new GeriGidVeHesapFirlat(m_robotDrive, topSubsystem, visionSubsystem));
    NamedCommands.registerCommand("HareketVeFirlat",
        new HareketVeFirlat(m_robotDrive, topSubsystem, visionSubsystem));
    NamedCommands.registerCommand("SolHareketVeFirlat",
        new SolHareketVeFirlat(m_robotDrive, topSubsystem, visionSubsystem));

    configureButtonBindings();
    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Otonomlar :", autoChooser);

    

    // Sürüş Sistemi için varsayılan komutu ayarla (joystick ile sürüş)
    m_robotDrive.setDefaultCommand(
            new RunCommand(
                () -> {m_robotDrive.drive(
                  -MathUtil.applyDeadband(controller.getLeftY()*0.6, OIConstants.kDriveDeadband),
                  -MathUtil.applyDeadband(controller.getLeftX()*0.6, OIConstants.kDriveDeadband),
                  -MathUtil.applyDeadband(controller.getRightX()*0.5, OIConstants.kDriveDeadband),
                  true);
                },
                m_robotDrive));

  }

  private void configureButtonBindings() {

    /* 
    controller.rightTrigger().onTrue(LiftSubsystem.yukari()).onFalse(LiftSubsystem.dur());
    controller.leftTrigger().onTrue(LiftSubsystem.asagi()).onFalse(LiftSubsystem.dur());
    */
    
    // Fuel Sistemi
    controller.leftBumper().onTrue(Commands.runOnce(() -> topSubsystem.firlatma(), topSubsystem)).onFalse(Commands.runOnce(() -> topSubsystem.dur(), topSubsystem));
    controller.rightBumper().onTrue(Commands.runOnce(() -> topSubsystem.toplama(), topSubsystem)).onFalse(Commands.runOnce(() -> topSubsystem.dur(), topSubsystem));
    // Yeni Tetikleyici (Trigger) Kontrolleri
    // Right Trigger: Outtake
    controller.rightTrigger().onTrue(Commands.runOnce(() -> topSubsystem.outtake(), topSubsystem))
                            .onFalse(Commands.runOnce(() -> topSubsystem.dur(), topSubsystem));

    // Left Trigger: Nesne algıladığında Fırlatma
    controller.leftTrigger().onTrue(
        Commands.runOnce(() -> {
            if (visionSubsystem.hasTarget()) {
                topSubsystem.firlatma();
            }
        }, topSubsystem)
    ).onFalse(Commands.runOnce(() -> topSubsystem.dur(), topSubsystem));

    controller.leftStick().onTrue(m_robotDrive.sifirla());

    
  }

  /**
   * Seçilen otonom komutu döndürür.
   *
   * @return Otonom komutu.
   */
  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  

}
