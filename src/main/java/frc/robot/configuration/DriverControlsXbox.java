package frc.robot.configuration;

import static edu.wpi.first.units.Units.Degrees;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.RobotState;
import frc.robot.subsystems.Swerve.CommandSwerveDrivetrain;

public class DriverControlsXbox
{
    private final CommandXboxController controller = new CommandXboxController(0);

    private SlewRateLimiter xspeedLimiter;
    private SlewRateLimiter yspeedLimiter;
    private SlewRateLimiter rotLimiter;

    private RobotState robotState;

    // CTRE's examples
    // private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    // private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
    // private final SwerveRequest.RobotCentric forwardStraight = new
    // SwerveRequest.RobotCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    public DriverControlsXbox(RobotState robotstate, CommandSwerveDrivetrain swerve)
    {
        xspeedLimiter = new SlewRateLimiter(Constants.SWERVE.MaxSpeedAccel);
        yspeedLimiter = new SlewRateLimiter(Constants.SWERVE.MaxSpeedAccel);
        rotLimiter = new SlewRateLimiter(Constants.SWERVE.MaxAngularRateAccel);

        this.robotState = robotstate;

        // Reset Gyro
        controller.back()
                .onTrue(swerve
                        .runOnce(
                                () -> swerve.resetRotation(new Rotation2d(
                                        DriverStation.getAlliance().get() == Alliance.Red
                                                ? Degrees.of(0)
                                                : Degrees.of(180))))
                        .ignoringDisable(true));

        // controller.a().whileTrue(new
        // DriveAlongReef(FieldUtil.getFaceCenter(robotstate.swerve.getCurrentZone()).getRotation().getDegrees()));
        controller.start().onTrue(Commands.runOnce(() ->
        {
            robotState.elevator.setOverrideAutoAlign(!robotState.elevator.getOverrideAutoAlign());

        }));

    }

    public double getXSpeed()
    {
        // Drive left with -X (left)
        double value = -controller.getLeftY();
        double limiter = controller.getRightTriggerAxis() * value * 0.5;
        value -= limiter;
        value *= Math.abs(value);
        value *= Constants.SWERVE.MaxSpeed;
        value = xspeedLimiter.calculate(value);
        Logger.recordOutput("X-Speed", value);
        return value;
    }

    public double getYSpeed()
    {
        // Drive forward with -Y (forward)
        double value = -controller.getLeftX();
        double limiter = controller.getRightTriggerAxis() * value * 0.5;
        value -= limiter;
        value *= Math.abs(value);

        value *= Constants.SWERVE.MaxSpeed;
        value = yspeedLimiter.calculate(value);
        Logger.recordOutput("Y-Speed", value);
        return value;
    }

    public double getRotationRate()
    {
        // Spin ccw with -X (left)
        double value = -controller.getRightX();
        double limiter = controller.getRightTriggerAxis() * value * 0.5;
        value -= limiter;
        value *= Math.abs(value);
        value *= Constants.SWERVE.MaxAngularRate;
        value = rotLimiter.calculate(value);
        return value;
    }

    public int getSnapAngle()
    {
        return -1;
    }
}
