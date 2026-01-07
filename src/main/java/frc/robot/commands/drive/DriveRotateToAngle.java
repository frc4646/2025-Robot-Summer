package frc.robot.commands.drive;

import frc.robot.RobotContainer;
import frc.robot.configuration.Constants;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.FieldCentricFacingAngle;
import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.util.FieldUtil;

public class DriveRotateToAngle extends Command
{

    private final PhoenixPIDController turnPID = new PhoenixPIDController(
            Constants.SWERVE.PID_ROTATION_KP,
            Constants.SWERVE.PID_ROTATION_KI,
            Constants.SWERVE.PID_ROTATION_KD);

    FieldCentricFacingAngle pointAtTarget = new SwerveRequest.FieldCentricFacingAngle()
            .withDriveRequestType(DriveRequestType.Velocity);
    private double desiredAngleDegrees;
    private boolean flipFieldPointIfRed;

    public DriveRotateToAngle(double angleInDegrees, boolean flipFieldPointIfRed)
    {
        desiredAngleDegrees = angleInDegrees;
        this.flipFieldPointIfRed = flipFieldPointIfRed;
        addRequirements(RobotContainer.SWERVE);
        pointAtTarget.HeadingController = turnPID;
        pointAtTarget.HeadingController.enableContinuousInput(-Math.PI, Math.PI);
    }

    public DriveRotateToAngle(double angleInDegrees)
    {
        this(angleInDegrees, false);
    }

    @Override
    public void execute()
    {
        if (flipFieldPointIfRed)
        {
            desiredAngleDegrees = FieldUtil.apply(Rotation2d.fromDegrees(desiredAngleDegrees)).getDegrees();
        }
        RobotContainer.SWERVE.setControl(pointAtTarget
                .withTargetDirection(Rotation2d.fromDegrees(desiredAngleDegrees))
                .withRotationalDeadband(Constants.SWERVE.ROTATIONAL_RATE_DEADBAND)
                .withVelocityX(RobotContainer.CONTROLS_DRIVE.getXSpeed())
                .withVelocityY(RobotContainer.CONTROLS_DRIVE.getYSpeed()));
    }
}
