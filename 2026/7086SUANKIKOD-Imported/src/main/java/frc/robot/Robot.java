package frc.robot;
import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.DoubleSolenoid.Value;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.motorcontrol.PWMTalonSRX;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj.DoubleSolenoid;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.motorcontrol.MotorControllerGroup;
import edu.wpi.first.wpilibj.motorcontrol.PWMSparkMax;
import edu.wpi.first.wpilibj.ADXRS450_Gyro;

//import edu.wpi.first.wpilibj.Encoder;
//import edu.wpi.first.wpilibj.PowerDistribution;
//import edu.wpi.first.wpilibj.Solenoid;
//import edu.wpi.first.wpilibj.DriverStation;

public class Robot extends TimedRobot {
  
  private final PWMTalonSRX solMotorArka = new PWMTalonSRX(0);
  private final PWMTalonSRX sagMotorArka = new PWMTalonSRX(1);
  private final PWMTalonSRX solMotorOn = new PWMTalonSRX(3);
  private final PWMTalonSRX sagMotorOn = new PWMTalonSRX(2);

  private final MotorControllerGroup sagMotorlar = new MotorControllerGroup(sagMotorArka, sagMotorOn);
  private final MotorControllerGroup solMotorlar = new MotorControllerGroup(solMotorOn, solMotorArka);
  private final DifferentialDrive robotDrive = new DifferentialDrive(solMotorlar, sagMotorlar);

  private final XboxController driveControl = new XboxController(0);
  private final Joystick sistemControl = new Joystick(0);
  private Timer zaman = new Timer();
  private Timer zaman1 = new Timer();
  private final Spark lift = new Spark(9);
  private final Spark onkol = new Spark(5);
  private final DoubleSolenoid solenoid = new DoubleSolenoid(PneumaticsModuleType.CTREPCM, 0,1);
  private final DoubleSolenoid solenoid2 = new DoubleSolenoid(PneumaticsModuleType.CTREPCM, 2,3);
  
  private final ADXRS450_Gyro gyro = new ADXRS450_Gyro();
  private final DigitalInput liftSwitch = new DigitalInput(8);

  //private final Encoder encoder = new Encoder(0, 1);

  boolean yukarida = false;
  boolean robotDon = false;
  double hedeflenenDonusAcisi = 0;

  @Override
  public void robotInit() 
  {
    CameraServer.startAutomaticCapture();
    CameraServer.getServer();
    solMotorlar.setInverted(true);
    PWMSparkMax.checkMotors();
    
  }
  

  // ---------------- Dönüş Fonksiyonu ----------------
  public void don(double hedeflenenDonusAcisi){
    if(robotDon){
      double hataliDerece = Math.abs(hedeflenenDonusAcisi - gyro.getAngle());
      double motorGucu = (hataliDerece / 100);
      if(hataliDerece > 50) {
        solMotorlar.set(0.5);
        sagMotorlar.set(-0.5);
      }
      else{
        if((Math.abs(hataliDerece)) >= 2)
        {
          if(hedeflenenDonusAcisi < 0)
          {
            solMotorlar.set(-motorGucu);
            sagMotorlar.set(motorGucu);
          }
          else{
            solMotorlar.set(motorGucu);
            sagMotorlar.set(-motorGucu);
          }
        } 
        else{
          robotDon = false;
        }
      }
    }
  }

  @Override
  public void autonomousInit() 
  {/* 
    gyro.reset(); */ 
    zaman.reset();
    zaman.start();
    zaman1.reset();
  }

  @Override
  public void autonomousPeriodic() 
  {
    if(zaman.get() <= 0.7){
      onkol.set(0.45);
      lift.set(1);
    }
    else if(zaman.get() <= 1.5){
      onkol.set(0);
      lift.set(1);
    }

    if(liftSwitch.get() == false){
      lift.set(0);
      yukarida = true;
      zaman1.start();
    }

    if(yukarida){
      if(zaman1.get() <= 1){
        solenoid2.set(Value.kForward);
      }
      else if(zaman1.get() <= 1.5){
        solenoid.set(Value.kForward);
      }
      else if (zaman1.get() <= 1.8)
      {
        solenoid2.set(Value.kReverse);
      }
      else if (zaman1.get() <= 2)
      {
        lift.set(-1);
        onkol.set(-0.85);
      }
      else if(zaman1.get() <= 3.2){
        onkol.set(-0.85);
        lift.set(-1);
        robotDrive.arcadeDrive(0.6, 0);
      }
      else if(zaman1.get() <= 3.7){
        onkol.set(-0.85);
        lift.set(-1);
        robotDrive.arcadeDrive(0.65, 0);
      }
      else if(zaman1.get() <= 4.9){
        onkol.set(0);
        lift.set(-1);
        robotDrive.arcadeDrive(0.65, 0);
      }
      else if(zaman1.get() <= 5.4){
        lift.set(0);
        robotDrive.arcadeDrive(0.7, 0);
      }
      else if(zaman1.get() <= 6.4)
      {
        robotDrive.arcadeDrive(0, 0);
        yukarida = false;
      }
    }
    
    
  }

  @Override
  public void teleopInit() 
  {
    gyro.reset();
  }

  @Override
  public void teleopPeriodic() 
  {

    if(!robotDon){
      robotDrive.arcadeDrive(driveControl.getLeftY(), driveControl.getRightX());
    }

    // ---------------------- Dönüş Sistemi ----------------------

    if(sistemControl.getPOV() == 90) { // 90 Derece Sağa Dön
      gyro.reset();
      robotDon = true;
      don(90);
    }

    else if(sistemControl.getPOV() == 270) { // 90 Derece Sola Dön
      gyro.reset();
      robotDon = true;
      don(-90);
    }

    else if(sistemControl.getPOV() == 180) { // 180 Derece Sağa (Arkaya) Dön 
      gyro.reset();
      robotDon = true;
      don(180);
    }
    if(sistemControl.getRawButton(9)){
    }
    else{
    }


    // ---------------------- Kıskaç Sistemi ----------------------

    if(sistemControl.getRawButton(5)) { // Kıskaç Kapat
      solenoid.set(Value.kForward); 
    }

    else if(sistemControl.getRawButton(6)) {  // Kıskaç Aç
      solenoid.set(Value.kReverse);
    }

    else{
      solenoid.set(Value.kOff);
    }
    
    
    // ---------------------- Lift Sistemi ----------------------

    if(sistemControl.getThrottle() > 0.10) { // Lift Yukarı
      lift.set(1);
    }

    else if(sistemControl.getTwist() > 0.10) { // Lift Aşağı
      lift.set(-1);
    }

    else{
      lift.set(0);
    }
    
    
    // ---------------------- Kıskaç Uzatma ----------------------

    if(sistemControl.getRawButton(4)) { // Kıskaç Uzat
      solenoid2.set(Value.kForward);
    }
    
    if(sistemControl.getRawButton(1)) { // Kıskaç Kısalt
      solenoid2.set(Value.kReverse);
    }

      
    // ---------------------- Ön Dirsek ----------------------

    if(sistemControl.getRawButton(2)) { // Ön Dirsek İndir
      onkol.set(0.85);
    }

    else if(sistemControl.getRawButton(3)){ // Ön Dirsek Kaldır
      onkol.set(-0.85);
    }

    else{
      onkol.set(0);
    }
  }
}
