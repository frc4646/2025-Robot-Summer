package frc.robot.subsystems.Development;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.servomotor.ServoMotorSubsystem;
import frc.lib.servomotor.ServoMotorViz;
import frc.lib.servomotor.ServoMotorViz.VizConfig;
import frc.lib.servomotor.motors.ServoMotorTalonFX;
import frc.robot.RobotState;

/**
 * Subsystem for controlling the robot's arm using a servo motor.
 * Includes commands for moving the arm to specific positions and maintaining its current position.
 * Extends the ServoMotorSubsystem class with a ServoMotorTalonFX motor.
 */
public class DevelopmentSubsystem extends ServoMotorSubsystem<ServoMotorTalonFX>
{
    private RobotState robotState;
    private Angle positionCmd;
    private ServoMotorViz vizArm;

    public DevelopmentSubsystem(RobotState robotState)
    {
        super(DevelopmentConstants.getServoMotor());

        this.robotState = robotState;

        setCurrentPositionAsZero();

        // set default command to save current position, then hold it
        setDefaultCommand(Commands.runOnce(() ->
        {
            positionCmd = getActuals().getAngle();
        }).andThen(getServoCommands().setTargetAngle(() -> positionCmd))
                .withName(getName() + " Maintain Current (default)"));

        vizArm = ServoMotorViz.addPivot(getName(),
                DevelopmentConstants.ORIGIN,
                () -> getActuals().getAngle(),
                new VizConfig(Color.kRed, Degrees.zero(), DevelopmentConstants.ARM_LENGTH));

    }

    @Override
    public void periodic()
    {
        super.periodic();

        // update the global robot state
        // robotState.arm.setAngle(getActuals().getAngle());

        vizArm.update();
    }

}
