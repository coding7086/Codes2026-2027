package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.KitlemeConstants;
import frc.robot.LimelightHelpers;

public class KitlemeSubsystem extends SubsystemBase {

    private static final String LIMELIGHT_NAME = "limelight";

    private final PIDController strafePid = new PIDController(
        KitlemeConstants.kStrafeP, 
        KitlemeConstants.kStrafeI, 
        KitlemeConstants.kStrafeD
    );

    private final PIDController rotationPid = new PIDController(
        KitlemeConstants.kRotationP, 
        KitlemeConstants.kRotationI, 
        KitlemeConstants.kRotationD
    );

    public KitlemeSubsystem() {
        strafePid.setSetpoint(0.0);
        strafePid.setTolerance(KitlemeConstants.kToleranceDegrees);

        rotationPid.setSetpoint(0.0);
        rotationPid.setTolerance(KitlemeConstants.kToleranceDegrees);
    }

    public double getStrafeOutput() {
        if (!LimelightHelpers.getTV(LIMELIGHT_NAME)) {
            return 0.0;
        }

        double tx = LimelightHelpers.getTX(LIMELIGHT_NAME);
        
        double output = strafePid.calculate(-tx);

        return MathUtil.clamp(output, -KitlemeConstants.kMaxOutput, KitlemeConstants.kMaxOutput);
    }

    public double getRotationOutput() {
        if (!LimelightHelpers.getTV(LIMELIGHT_NAME)) {
            return 0.0;
        }

        double tx = LimelightHelpers.getTX(LIMELIGHT_NAME);
        
        double output = rotationPid.calculate(-tx);

        return MathUtil.clamp(output, -KitlemeConstants.kMaxOutput, KitlemeConstants.kMaxOutput);
    }

    public boolean isAligned() {
        // Hem strafe hem rotation tolerans içindeyse hizalanmış sayılırız.
        // tx değerleri aynı olduğu için genellikle aynı anda hizalanırlar.
        return strafePid.atSetpoint() && rotationPid.atSetpoint();
    }
}
