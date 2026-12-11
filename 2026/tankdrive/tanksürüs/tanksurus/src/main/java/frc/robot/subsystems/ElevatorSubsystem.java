package frc.robot.subsystems;

import com.ctre.phoenix.motorcontrol.ControlMode;
import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.can.VictorSPX;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ElevatorConstants;

public class ElevatorSubsystem extends SubsystemBase {
    private final VictorSPX asansorMotor = new VictorSPX(ElevatorConstants.elevatormotor);

    public ElevatorSubsystem() {
        asansorMotor.setInverted(ElevatorConstants.elevatormotorters);
        asansorMotor.setNeutralMode(NeutralMode.Brake);
    }

    public void setHiz(double hiz) {
        asansorMotor.set(ControlMode.PercentOutput, hiz);
    }

    public void durdur() {
        asansorMotor.set(ControlMode.PercentOutput, 0.0);
    }

    public Command YukariKomutu() {
        return this.runEnd(
            () -> setHiz(ElevatorConstants.kAsansorHizi), 
            () -> durdur()
        ).withTimeout(3.0); 
    }

    public Command AsagiKomutu() {
        return this.runEnd(
            () -> setHiz(-ElevatorConstants.kAsansorHizi), 
            () -> durdur()
        ).withTimeout(3.0);
    }
}

