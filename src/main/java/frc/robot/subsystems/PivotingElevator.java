package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.servomotor.ServoMotorViz;
import frc.lib.servomotor.ServoMotorViz.VizConfig;
import frc.robot.RobotState;
import frc.robot.subsystems.Arm.ArmConstants;
import frc.robot.subsystems.Arm.ArmSubsystem;
import frc.robot.subsystems.Elevator.ElevatorSubsystem;
import frc.robot.subsystems.Wrist.WristSubsystem;

public class PivotingElevator extends SubsystemBase
{
    public static Setpoint SETPOINT_HOME = new Setpoint(Degrees.of(0), Inches.of(0), Degrees.of(0));
    public static Setpoint SETPOINT_STOW = new Setpoint(Degrees.of(0), Inches.of(5), Degrees.of(0));
    public static Setpoint SETPOINT_INTAKE = new Setpoint(Degrees.of(10), Inches.of(20), Degrees.of(-10));
    public static Setpoint SETPOINT_LOW = new Setpoint(Degrees.of(45), Inches.of(30), Degrees.of(0));
    public static Setpoint SETPOINT_BACK = new Setpoint(Degrees.of(65), Inches.of(100), Degrees.of(170));

    protected final ArmSubsystem arm;
    protected final ElevatorSubsystem elevator;
    protected final WristSubsystem wrist;

    protected RobotState robotState;
    Distance defaultCommandHoldingDistance;

    protected ServoMotorViz vizArm;
    protected ServoMotorViz vizWrist;

    public PivotingElevator(RobotState robotState)
    {
        super("PivotingElevator");
        this.robotState = robotState;

        this.arm = new ArmSubsystem(robotState);
        this.elevator = new ElevatorSubsystem(robotState);
        this.wrist = new WristSubsystem(robotState);

        // hold the current position, not the last setpoint
        this.setDefaultCommand(defaultCommand());

        vizArm = ServoMotorViz.addPivotingElevator(getName() + "Pivoting",
                ArmConstants.ORIGIN,
                () -> arm.getActuals().getAngle(),
                () -> elevator.getActuals().getDistance(),
                new VizConfig(Color.kRed, Degrees.of(0), Inches.one()));

        vizWrist = ServoMotorViz.addPivot(getName() + "Wrist",
                vizArm.getMechanism(),
                () -> wrist.getActuals().getAngle(),
                new VizConfig(Color.kBlue, Degrees.zero(), Inches.of(8)));
    }

    @Override
    public void periodic()
    {
        super.periodic();
        arm.periodic();
        elevator.periodic();
        wrist.periodic();

        vizArm.update();
        vizWrist.update();
    }

    public Command defaultCommand()
    {
        Setpoint setpoint = new Setpoint();
        return runOnce(() ->
        {
            setpoint.angle = arm.getActuals().getAngle();
            setpoint.distance = elevator.getActuals().getDistance();
            setpoint.wristAngle = wrist.getActuals().getAngle();
        }).andThen(Commands.run(() ->
        {
            setTarget(setpoint.angle, setpoint.distance, setpoint.wristAngle);
        })).withName(getName() + " Maintain Current");
    }

    public Command setTarget(Setpoint setpoint)
    {
        return setTarget(setpoint.angle, setpoint.distance, setpoint.wristAngle);
    }

    /**
     * Set all targets. Uses each subsystem's command factory, instead of direct set calls.
     * 
     * @param angle
     * @param distance
     * @param wristAngle
     * @return
     */
    public Command setTarget(Angle angle, Distance distance, Angle wristAngle)
    {
        // This could be a complex command that does some coordination motion
        // where it applies limits to the arm (or elevator) based on where the other one is
        return Commands.parallel(
                arm.getServoCommands().setTargetAngle(angle),
                elevator.getServoCommands().setTargetDistance(distance),
                wrist.getServoCommands().setTargetAngle(() ->
                {
                    return wristAngle.minus(arm.getActuals().getAngle());
                }));
    }

    public Command setTargetCoordinated(Setpoint setpoint)
    {
        return Commands.run(
                () ->
                {
                    Angle angle = setpoint.angle;
                    Distance distance = setpoint.distance;
                    Angle wristAngle = setpoint.wristAngle;

                    // do some bounds checking to make sure we don't hit anything

                    arm.getServoMotor().setTargetAngle(angle);
                    elevator.getServoMotor().setTargetDistance(distance);
                    wrist.getServoMotor().setTargetAngle(wristAngle);
                });
    }

    public static class Setpoint
    {
        public Angle angle;
        public Distance distance;
        public Angle wristAngle;

        public Setpoint()
        {
            this.angle = Degrees.of(0);
            this.distance = Inches.of(0);
            this.wristAngle = Degrees.of(0);
        }

        public Setpoint(Angle angle, Distance distance, Angle wristAngle)
        {
            this.angle = angle;
            this.distance = distance;
            this.wristAngle = wristAngle;
        }
    }

}
