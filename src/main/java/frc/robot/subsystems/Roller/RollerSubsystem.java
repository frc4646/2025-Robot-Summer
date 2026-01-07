// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.Roller;

import static edu.wpi.first.units.Units.Inches;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.lib.servomotor.ServoMotorSubsystem;
import frc.lib.servomotor.motors.ServoMotorTalonFX;
import frc.robot.RobotState;

/**
 * An example subsystem that could be a roller intake, a flywheel/shooter, a feeder, etc.
 */
public class RollerSubsystem extends ServoMotorSubsystem<ServoMotorTalonFX>
{
    private RobotState robotState;

    /** Creates a new default RollerSubsystem. */
    public RollerSubsystem(RobotState robotState)
    {
        super(RollerConstants.getServoMotor());
        this.robotState = robotState;

        this.setDefaultCommand(getServoCommands().setTargetDutyCycle(() -> 0));
    }

    public void periodic()
    {
        super.periodic();
        robotState.examples.setRollerDistance(getActuals().getDistance());
    }

    public Command jiggle()
    {
        return new SequentialCommandGroup(
                getServoCommands().setRelativeDistance_UntilAtDistance(Inches.of(3), Inches.of(.2)),
                getServoCommands().setRelativeDistance_UntilAtDistance(Inches.of(-3), Inches.of(.2)));
    }

    public Command rollerAtVelocity(AngularVelocity velocity)
    {
        return getServoCommands().setTargetAngularVelocity(() -> velocity);
    }
}
