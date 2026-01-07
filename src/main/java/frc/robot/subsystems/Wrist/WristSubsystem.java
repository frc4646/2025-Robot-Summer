package frc.robot.subsystems.Wrist;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.lib.servomotor.ServoMotorSubsystem;
import frc.lib.servomotor.motors.ServoMotorTalonFX;
import frc.robot.RobotState;

/**
 * Subsystem for controlling the robot's arm using a servo motor.
 * Includes commands for moving the arm to specific positions and maintaining its current position.
 * Extends the ServoMotorSubsystem class with a ServoMotorTalonFX motor.
 */
public class WristSubsystem extends ServoMotorSubsystem<ServoMotorTalonFX>
{
    private RobotState robotState;
    private Angle positionCmd;

    public WristSubsystem(RobotState robotState)
    {
        super(WristConstants.getServoMotor());

        this.robotState = robotState;

        setCurrentPositionAsZero();

        // set default command to save current position, then hold it
        setDefaultCommand(Commands.runOnce(() ->
        {
            positionCmd = getActuals().getAngle();
        }).andThen(getServoCommands().setTargetAngle(() -> positionCmd))
                .withName(getName() + " Maintain Current (default)"));
    }

    @Override
    public void periodic()
    {
        super.periodic();

        // update the global robot state
        // robotState.arm.setAngle(getActuals().getAngle());
    }

    public Command jogAndThenZero()
    {
        return new ParallelCommandGroup(
                getServoCommands().withoutSoftLimitsTemporarily(),
                getServoCommands().setTargetDutyCycle(() -> -0.1)).finallyDo(() ->
                {
                    setCurrentPositionAsZero();
                });
    }

    public Command goToZeroPointCommand()
    {
        return getServoCommands().setTargetAngle_UntilAtAngle(() -> Degrees.of(0), Degrees.of(10));
    }

    public Command goToPositivePositionCommand()
    {
        return getServoCommands().setTargetAngle_UntilAtAngle(() -> Degrees.of(30), Degrees.of(10));
    }

    public Command goToNegativePositionCommand()
    {
        return getServoCommands().setTargetAngle_UntilAtAngle(() -> Degrees.of(-30), Degrees.of(10));
    }

    public Command wiggle()
    {
        return new SequentialCommandGroup(
                goToNegativePositionCommand(),
                goToPositivePositionCommand()).repeatedly();
    }

}
