package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;

public class KitlemeSubsystem extends SubsystemBase {

    private static final String LIMELIGHT_NAME = "limelight";

    private static final double MAX_OUTPUT = 0.4;

    private final PIDController xPid = new PIDController(0.06, 0.0, 0.0);

    public KitlemeSubsystem() {
        xPid.setSetpoint(0.0);
        xPid.setTolerance(0.5);
    }

    public double getStrafeOutput() {
        if (!LimelightHelpers.getTV(LIMELIGHT_NAME)) {
            return 0.0;
        }

        double tx = LimelightHelpers.getTX(LIMELIGHT_NAME);

        double output = xPid.calculate(tx);

        return MathUtil.clamp(output, -MAX_OUTPUT, MAX_OUTPUT);
    }

    public boolean isAligned() {
        return xPid.atSetpoint();
    }
}
