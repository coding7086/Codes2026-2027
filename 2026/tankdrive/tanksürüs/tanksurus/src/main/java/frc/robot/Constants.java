package frc.robot;

public final class Constants {
  public static final class DriveConstants {
    // SOL taraf: 1 Talon + 1 Spark
    public static final int kSolOnCanId = 2;
    public static final int kSolArkaPwmPort = 8;

    // 2 Talon
    public static final int kSagOnCanId = 1;
    public static final int kSagArkaCanId = 3;

    public static final boolean kSolTers = false;
    public static final boolean kSagTers = true;

    public static final int kSurucuKumandaPort = 0;

    // Maksimum çıkış
    public static final double kSurusHizLimiti = 0.8;
    public static final double kDeadband = 0.05;
    public static final boolean kSquareInputs = true;

    public static final double kSlewRate = 4.0;

    // Akım koruması
    public static final boolean kAkimLimitiAktif = true;
    public static final double kAkimLimiti = 40.0;
    public static final double kPikAkim = 60.0;
    public static final double kPikSure = 0.5;
  }

  public static final class PneumaticsConstants {
    public static final int kPcmCanId = 0;

    public static final int kPistonUzatKanal = 4;
    public static final int kPistonCekKanal = 5;
    public static final int kPiston2UzatKanal = 6;
    public static final int kPiston2CekKanal = 7;

    public static final boolean kPistonTers = false;
  }

  public static final class ElevatorConstants {
  
    public static final int elevatormotor = 14;
    public static final boolean elevatormotorters = false;

    public static final double kAsansorSure = 3.0;
    public static final double kAsansorHizi = 0.85;
  }

  
}
