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
import frc.robot.subsystems.KolSubsystem;
import frc.robot.subsystems.TopSubsystem;
import frc.robot.subsystems.KitlemeSubsystem;
import frc.robot.subsystems.VisionSubsystem;
import frc.robot.commands.MesafeFirlat;
import frc.robot.commands.MesafeTopla;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;


import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

public class RobotContainer {
  
  private final DriveSubsystem m_robotDrive;
  private final TopSubsystem topSubsystem;
  private final KolSubsystem kolSubsystem;
  private final KitlemeSubsystem kitlemeSubsystem;
  private final VisionSubsystem visionSubsystem;
  private final SendableChooser<Command> autoChooser; // Pathplanner Smartdashboard Otonom Seçici.

  CommandXboxController controller = new CommandXboxController(OIConstants.kDriverControllerPort); 
  XboxController degerController = new XboxController(OIConstants.kDriverControllerPort);
  CommandXboxController controller2 = new CommandXboxController(OIConstants.kSupportControllerPort);
  public RobotContainer() {

    // 1. ADIM: Bağımsız subsystem'leri oluştur
    topSubsystem = new TopSubsystem();
    kolSubsystem = new KolSubsystem();
    kitlemeSubsystem = new KitlemeSubsystem();
    visionSubsystem = new VisionSubsystem();

    // 2. ADIM: PathPlanner NamedCommands - DriveSubsystem'den (AutoBuilder) ÖNCE kayıt edilmeli!
    NamedCommands.registerCommand("MesafeFirlat", new MesafeFirlat(topSubsystem, visionSubsystem));
    NamedCommands.registerCommand("MesafeTopla", new MesafeTopla(topSubsystem,kolSubsystem));

    // 3. ADIM: DriveSubsystem'i (AutoBuilder'ı tetikler) şimdi oluştur
    m_robotDrive = new DriveSubsystem();

    configureButtonBindings();
    visionSubsystem.setDriveSubsystem(m_robotDrive);

    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Otonomlar :", autoChooser);

    

    m_robotDrive.setDefaultCommand(
    new RunCommand(
        () -> {

          double xSpeed = MathUtil.applyDeadband(
              controller.getLeftY() * 0.6,
              OIConstants.kDriveDeadband
          );

          double ySpeed;

          //KİTLEME AKTİF Mİ?
          if (controller.x().getAsBoolean()) {
              ySpeed = kitlemeSubsystem.getStrafeOutput();
            
          } else {
              ySpeed = MathUtil.applyDeadband(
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

  private void configureButtonBindings() {     
                                                                                  
    // Fuel Sistemi
    controller.leftBumper().onTrue(topSubsystem.firlatma(visionSubsystem::getDistanceMeters)).onFalse(topSubsystem.dur());
    controller.rightBumper().whileTrue(topSubsystem.toplama()).onFalse(topSubsystem.dur());
    

    // Silecek kolu kontrolü - tek basışta harekete başlar, limit switch'e değince otomatik durur
    controller.rightTrigger().onTrue(kolSubsystem.kolkaldir());  // Sağ Tetik: kol iner
    controller.leftTrigger().onTrue(kolSubsystem.kolindir());  // Sol Tetik: kol kalkar
    
    // Y butonu: Hedef görülmediğinde manuel (sabit %80) atış
    controller.povDown().onTrue(topSubsystem.sabitFirlatma(0.8)).onFalse(topSubsystem.dur());
    
    // B tuşu: AprilTag Aim Lock
    controller.b().whileTrue(
      new RunCommand(
          () -> m_robotDrive.drive(
              MathUtil.applyDeadband(controller.getLeftY(), OIConstants.kDriveDeadband),
              MathUtil.applyDeadband(controller.getLeftX(), OIConstants.kDriveDeadband),
              kitlemeSubsystem.getRotationOutput(), 
              true
          ),
          m_robotDrive
      )
    );

    controller.y().whileTrue(topSubsystem.OutShoot()).onFalse(topSubsystem.dur());

    // Sol Tetik: Limelight ile Apriltag Hizalanma ve Atış
    /* controller.leftTrigger().onTrue(new InstantCommand(() -> visionSubsystem.setTargetingPipeline(true), visionSubsystem))
        .whileTrue(
            Commands.parallel(
                // Hizalama: Robotu hedefle hem yan hem de dönel olarak hizalar
                new RunCommand(
                    () -> m_robotDrive.drive(
                        0, // İleri-geri hareket yok (istenirse eklenebilir)
                        kitlemeSubsystem.getStrafeOutput(),
                        kitlemeSubsystem.getRotationOutput(),
                        false // Hizalanma için robot-relative daha uygun olabilir
                    ),
                    m_robotDrive
                ),
                // Atış: Hizalanma sağlandığında atış dizisini başlatır
                Commands.waitUntil(kitlemeSubsystem::isAligned)
                    .andThen(topSubsystem.firlatma(visionSubsystem::getDistanceMeters))
            )
        )
        .onFalse(new SequentialCommandGroup(
            new InstantCommand(() -> visionSubsystem.setTargetingPipeline(false), visionSubsystem),
            topSubsystem.dur()
        )); */

    controller.leftStick().onTrue(m_robotDrive.sifirla());
    //limelight kitleme
    


    
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  

}
