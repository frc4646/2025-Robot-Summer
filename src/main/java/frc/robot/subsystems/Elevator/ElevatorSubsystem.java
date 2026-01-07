package frc.robot.subsystems.Elevator;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.InchesPerSecond;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import frc.lib.servomotor.ServoMotorSubsystem;
import frc.lib.servomotor.ServoMotorViz;
import frc.lib.servomotor.ServoMotorViz.VizConfig;
import frc.lib.servomotor.motors.ServoMotorTalonFX;
import frc.lib.util.StabilityCounter;
import frc.robot.RobotState;

/**
 * The ElevatorSubsystem class is responsible for controlling the robot's
 * elevator mechanism.
 * It extends the ServoMotorSubsystem and uses motor inputs to manage and adjust
 * the elevator's
 * position, interfacing with the RobotState to update the robot's elevator
 * height in real time.
 * This class provides commands for maintaining position setpoints and blocking
 * motion until
 * the desired position is reached using motion magic. The default command
 * ensures the elevator
 * holds its current setpoint.
 */

public class ElevatorSubsystem extends ServoMotorSubsystem<ServoMotorTalonFX>
{

    protected RobotState robotState;
    private StabilityCounter stabilityCounterAtBottom;
    Distance defaultCommandHoldingDistance;
    protected ServoMotorViz vizElevator;

    public ElevatorSubsystem(RobotState robotState)
    {

        super(ElevatorConstants.getServoMotor());
        this.robotState = robotState;

        stabilityCounterAtBottom = new StabilityCounter(ElevatorConstants.STABILITY_CYCLE_COUNT,
                () -> Math.abs(getActuals().velocityInchesPerSecond) < ElevatorConstants.AT_BOTTOM_SPEED.in(InchesPerSecond)
                        && getActuals().currentStatorAmps > 30);

        setCurrentPositionAsZero();

        // hold the current position, not the last setpoint
        this.setDefaultCommand(
                getServoCommands().setTargetDistance(() -> defaultCommandHoldingDistance)
                        .beforeStarting(() ->
                        {
                            defaultCommandHoldingDistance = getTargets().getDistance();
                        })
                        .withName(getName() + " Maintain Current"));

        vizElevator = ServoMotorViz.addElevator(getName() + "Elevator", ElevatorConstants.ORIGIN, () -> getActuals().getDistance(),
                new VizConfig(Color.kGreen, Degrees.of(90), Inches.of(12)));
    }

    @Override
    public void periodic()
    {
        super.periodic();
        robotState.elevator.setHeight(getActuals().getDistance());
        robotState.elevator.setCommandedHeight(getTargets().getDistance());

        stabilityCounterAtBottom.calculate();

        // while we are disabled, set the setpoint to the current position to prevent any motion on enable
        if (DriverStation.isDisabled())
        {
            getServoCommands().setTargetDistance(getActuals().getDistance());
        }

        vizElevator.update();
    }

    public Command positionElevator(Distance targetHeight)
    {
        return run(() ->
        {
            getServoCommands().setTargetDistanceDynamic(targetHeight,
                    ElevatorConstants.defaultMotionMagicVelocity,
                    ElevatorConstants.defaultMotionMagicAccel,
                    0);
            // Distance currentHeight = getCurrentPositionDistance();
            // LinearVelocity currentVelocity = getCurrentVelocityLinear();

            // boolean targetLessThanHome = targetHeight.lt(ElevatorConstants.HOMING_RANGE);
            // int slotId = 1;

            // if (targetHeight.gt(ElevatorConstants.SLOT_1_HEIGHT_MAX))
            // {
            // slotId = 0;
            // }

            // // if goal is below home, and we're close to the home, use slower motion magic params
            // if (targetLessThanHome
            // && currentHeight.lt((ElevatorConstants.HOMING_RANGE.plus(ElevatorConstants.HOMING_RANGE_TOLERANCE))))
            // {
            // if (robotState.getGamePieceMode() == GamePieceMode.Algae)
            // {
            // setTargetDistance(targetHeight,
            // ElevatorConstants.algaeMotionMagicVelocity,
            // ElevatorConstants.algaeMotionMagicAccel,
            // slotId);
            // Logger.recordOutput(getName() + "/SetpointGains", "AlgaeSlow");
            // }
            // else
            // {
            // setTargetDistance(targetHeight,
            // ElevatorConstants.slowMotionMagicVelocity,
            // ElevatorConstants.slowMotionMagicAccel,
            // slotId);
            // Logger.recordOutput(getName() + "/SetpointGains", "Slow");
            // }
            // }
            // else
            // {

            // if (robotState.getGamePieceMode() == GamePieceMode.Algae)
            // {

            // setTargetDistance(targetLessThanHome ? ElevatorConstants.HOMING_RANGE : targetHeight,
            // ElevatorConstants.algaeMotionMagicVelocity,
            // ElevatorConstants.algaeMotionMagicAccel,
            // slotId);
            // Logger.recordOutput(getName() + "/SetpointGains", "AlgaeDefault");
            // }
            // else
            // {

            // if (targetHeight.lt(currentHeight))
            // {
            // setTargetDistance(targetLessThanHome ? ElevatorConstants.HOMING_RANGE.div(2) : targetHeight,
            // ElevatorConstants.defaultMotionMagicVelocityDown,
            // ElevatorConstants.defaultMotionMagicAccelDown,
            // slotId);
            // Logger.recordOutput(getName() + "/SetpointGains", "DefaultDown");
            // }
            // else
            // {
            // setTargetDistance(targetLessThanHome ? ElevatorConstants.HOMING_RANGE.div(2) : targetHeight,
            // ElevatorConstants.defaultMotionMagicVelocity,
            // ElevatorConstants.defaultMotionMagicAccel,
            // slotId);
            // Logger.recordOutput(getName() + "/SetpointGains", "Default");
            // }
            // }
            // }
        });
    }

    Distance cummulativeZeroError = Units.Inches.of(0);

    public Command jogAndThenZero()
    {
        return Commands.runOnce(() ->
        {
            robotState.elevator.setHasZeroed(false);
        }).andThen(new ParallelCommandGroup(
                getServoCommands().withoutSoftLimitsTemporarily(),
                getServoCommands().setTargetDutyCycle(() -> -0.1))
                        .until(() -> stabilityCounterAtBottom.isStable()).andThen(() ->
                        {
                            cummulativeZeroError = cummulativeZeroError.plus(getActuals().getDistance());
                            Logger.recordOutput(getName() + "/ZeroDifference", getActuals().getDistance());
                            Logger.recordOutput(getName() + "/ZeroDifferenceCummulative", cummulativeZeroError);

                            setCurrentPositionAsZero();
                            robotState.elevator.setHasZeroed(true);
                            getServoCommands().setTargetDistance(Inches.of(0));
                        })
                        .beforeStarting(() -> stabilityCounterAtBottom.reset()));
    }

    public boolean counterIsStable()
    {
        return stabilityCounterAtBottom.isStable();
    }

    public Command positionUntilAtSetpoint(Distance distance)
    {
        return positionElevator(distance).until(getServoTriggers().atTargetPosition(Inches.of(1)));
    }

}
