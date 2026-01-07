package frc.robot.configuration;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.RobotState;
import frc.robot.subsystems.PivotingElevator;
import frc.robot.subsystems.Arm.ArmSubsystem;
import frc.robot.subsystems.Development.DevelopmentSubsystem;
import frc.robot.subsystems.DiffyWrist.DiffySubsystem;
import frc.robot.subsystems.DoubleArm.DoubleArmSubsystem;
import frc.robot.subsystems.Elevator.ElevatorSubsystem;

public class OperatorControls
{
    private final CommandXboxController controller = new CommandXboxController(1);

    private final RobotState robotState;

    public OperatorControls(RobotState robotState)
    {
        this.robotState = robotState;
    }

    public void configureSuperStructure()
    {
        // controller.x().whileTrue();

    }

    public void configureControls(ArmSubsystem armSubsystem)
    {
        // controller.x().whileTrue(armSubsystem.wiggle());

        controller.a().whileTrue(armSubsystem.goToPositivePositionCommand());
        controller.b().whileTrue(armSubsystem.goToNegativePositionCommand());
        controller.x().whileTrue(armSubsystem.getServoCommands().setTargetDutyCycle(() -> -0.5));
        controller.y().whileTrue(armSubsystem.getServoCommands().setTargetDutyCycle(() -> 0.5));

    }

    public void configureControls(ElevatorSubsystem elevatorSubsystem)
    {
        // controller.x().whileTrue(armSubsystem.wiggle());
        controller.leftBumper().whileTrue(elevatorSubsystem.positionUntilAtSetpoint(Inches.of(50)));
        controller.rightBumper().whileTrue(elevatorSubsystem.positionUntilAtSetpoint(Inches.of(5)));
        controller.back().whileTrue(elevatorSubsystem.getServoCommands().setTargetDutyCycle(() -> -0.5));
        controller.start().whileTrue(elevatorSubsystem.getServoCommands().setTargetDutyCycle(() -> 0.5));
    }

    public void configureControls(PivotingElevator pivot)
    {
        controller.a().whileTrue(pivot.setTarget(Degrees.of(0), Inches.of(0), Degrees.of(0)));
        controller.b().whileTrue(pivot.setTarget(Degrees.of(45), Inches.of(20), Degrees.of(0)));
        controller.x().whileTrue(pivot.setTarget(Degrees.of(65), Inches.of(30), Degrees.of(0)));
        controller.y().whileTrue(pivot.setTarget(Degrees.of(90), Inches.of(50), Degrees.of(0)));
    }

    public void configureControls(DoubleArmSubsystem arm)
    {
        controller.a().whileTrue(arm.setTarget(Degrees.of(0), Degrees.of(0)));
        controller.b().whileTrue(arm.setTarget(Degrees.of(0), Degrees.of(45)));
        controller.x().whileTrue(arm.setTarget(Degrees.of(45), Degrees.of(45)));
        controller.y().whileTrue(arm.setTarget(Degrees.of(90), Degrees.of(0)));

        controller.leftBumper().whileTrue(arm.setTarget(Inches.of(-15), Inches.of(15), false));
        controller.rightBumper().whileTrue(arm.setTarget(Inches.of(15), Inches.of(15), false));
        controller.back().whileTrue(arm.setTarget(Inches.of(-15), Inches.of(15), true));
        controller.start().whileTrue(arm.setTarget(Inches.of(15), Inches.of(15), true));

    }

    public void configureControls(DevelopmentSubsystem dev)
    {
        controller.a().whileTrue(dev.getServoCommands().setTargetVoltage(() -> Volts.of(12)));
        controller.b().whileTrue(dev.getServoCommands().setTargetVoltage(() -> Volts.of(-12)));
        controller.x().whileTrue(dev.getServoCommands().setTargetVoltage(() -> Volts.of(6)));
        controller.y().whileTrue(dev.getServoCommands().setTargetVoltage(() -> Volts.of(-6)));
    }

    public void configureControls(DiffySubsystem diffy)
    {
        controller.a().whileTrue(diffy.goTo(Degrees.of(90), Degrees.of(0)));
        controller.b().whileTrue(diffy.goTo(Degrees.of(180), Degrees.of(0)));
        controller.x().whileTrue(diffy.goTo(Degrees.of(0), Degrees.of(0)));
        // controller.y().whileTrue(diffy.goTo(Degrees.of(90), Degrees.of(180)));

        controller.leftBumper().whileTrue(diffy.goTo(Degrees.of(90), Degrees.of(-180)));
        controller.rightBumper().whileTrue(diffy.goTo(Degrees.of(90), Degrees.of(180)));

        controller.rightTrigger(.5).whileTrue(diffy.joystickControl(() -> controller.getLeftY(), () -> controller.getRightX()));
    }
}
