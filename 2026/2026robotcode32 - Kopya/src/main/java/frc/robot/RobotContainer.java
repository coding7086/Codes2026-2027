// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.OIConstants;

import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.TopSubsystem;
import frc.robot.subsystems.KitlemeSubsystem;
import frc.robot.subsystems.VisionSubsystem;
import frc.robot.commands.MesafeFirlat;
import frc.robot.commands.MesafeTopla;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;


import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

public class RobotContainer {
  
  private final DriveSubsystem m_robotDrive;
  private final TopSubsystem topSubsystem;
  private final KitlemeSubsystem kitlemeSubsystem = new KitlemeSubsystem();
  private final VisionSubsystem visionSubsystem;
  private final SendableChooser<Command> autoChooser; // Pathplanner Smartdashboard Otonom Seçici.

  CommandXboxController controller = new CommandXboxController(OIConstants.kDriverControllerPort); 
  XboxController degerController = new XboxController(OIConstants.kDriverControllerPort);

  public RobotContainer() {
    // 1. ADIM: Bağımsız subsystem'leri oluştur
    topSubsystem = new TopSubsystem();
    visionSubsystem = new VisionSubsystem();

    // 2. ADIM: PathPlanner NamedCommands - DriveSubsystem'den (AutoBuilder) ÖNCE kayıt edilmeli!
    NamedCommands.registerCommand("MesafeFirlat", new MesafeFirlat(topSubsystem, visionSubsystem));
    NamedCommands.registerCommand("MesafeTopla", new MesafeTopla(topSubsystem));

    // 3. ADIM: DriveSubsystem'i (AutoBuilder'ı tetikler) şimdi oluştur
    m_robotDrive = new DriveSubsystem();

    configureButtonBindings();
    visionSubsystem.setDriveSubsystem(m_robotDrive);

    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Otonomlar :", autoChooser);

    

    m_robotDrive.setDefaultCommand(
    new RunCommand(
        () -> {

          double xSpeed = -MathUtil.applyDeadband(
              controller.getLeftY() * 0.6,
              OIConstants.kDriveDeadband
          );

          double ySpeed;

          //KİTLEME AKTİF Mİ?
          if (controller.x().getAsBoolean()) {
              ySpeed = -kitlemeSubsystem.getStrafeOutput();
            
          } else {
              ySpeed = -MathUtil.applyDeadband(
                  controller.getLeftX() * 0.6,
                  OIConstants.kDriveDeadband
              );
          }

          double rot = -MathUtil.applyDeadband(
              controller.getRightX() * 0.5,
              OIConstants.kDriveDeadband
          );

          m_robotDrive.drive(
              xSpeed,
              ySpeed,
              rot,
              true
          );

        },
        m_robotDrive
    )
);


  }

  private void configureButtonBindings() {                                                                                       //RPM BURDA!!!!
    /*new JoystickButton(degerController, XboxController.Button.kY.value).whileTrue(new RunCommand(() -> topSubsystem.setShooterRPM(5000), topSubsystem))
        .onFalse(new InstantCommand(() -> topSubsystem.setShooterRPM(0), topSubsystem)); */
        

    // Fuel Sistemi
    controller.leftBumper().onTrue(topSubsystem.firlatma(visionSubsystem::getDistanceMeters)).onFalse(topSubsystem.dur());
    controller.rightBumper().whileTrue(topSubsystem.toplama()).onFalse(topSubsystem.dur());
    controller.rightTrigger().whileTrue(topSubsystem.indirme()).onFalse(topSubsystem.dur());
    controller.leftTrigger().whileTrue(topSubsystem.kaldirma()).onFalse(topSubsystem.dur());
    // B TUSU – AprilTag Aim Lock
controller.b().whileTrue(
  new RunCommand(
      () -> m_robotDrive.drive(
          -MathUtil.applyDeadband(controller.getLeftY(), OIConstants.kDriveDeadband),
          -MathUtil.applyDeadband(controller.getLeftX(), OIConstants.kDriveDeadband),
          kitlemeSubsystem.getStrafeOutput(), 
          true
      ),
      m_robotDrive
  )
);


    controller.leftStick().onTrue(m_robotDrive.sifirla());
    //limelight kitleme
    


    
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  

}
