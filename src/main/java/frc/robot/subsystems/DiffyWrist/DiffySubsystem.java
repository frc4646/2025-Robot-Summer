package frc.robot.subsystems.DiffyWrist;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.motor.TalonStatusSignals;
import frc.lib.servomotor.ServoMotorViz;
import frc.lib.servomotor.motors.ServoMotorTalonFX;

/**
 * Subsystem for controlling the robot's arm using a servo motor.
 * Includes commands for moving the arm to specific positions and maintaining its current position.
 * Extends the ServoMotorSubsystem class with a ServoMotorTalonFX motor.
 */
public class DiffySubsystem extends SubsystemBase
{
    private Angle positionCmd;
    ServoMotorViz viz;
    ServoMotorTalonFX talonLeft;
    ServoMotorTalonFX talonRight;
    private TalonStatusSignals statusSignals;

    // DifferentialMechanism diffyMech;

    public DiffySubsystem()
    {
        super(DiffyConstants.NAME);
        // super(ArmConstants.getServoMotor());

        // setCurrentPositionAsZero();

        // // set default command to save current position, then hold it
        // setDefaultCommand(Commands.runOnce(() ->
        // {
        // positionCmd = getActuals().getAngle();
        // }).andThen(getServoCommands().setTargetAngle(() -> positionCmd))
        // .withName(getName() + "Maintain Current (default)"));

        // viz = ServoMotorViz.addPivot(getName(),
        // ArmConstants.ORIGIN, () -> getActuals().getAngle(),
        // new VizConfig(Color.kHotPink, Degrees.of(0), ArmConstants.ARM_LENGTH));

        talonLeft = new ServoMotorTalonFX(DiffyConstants.getServoConfigLeft());
        talonRight = new ServoMotorTalonFX(DiffyConstants.getServoConfigRight());

        // diffyMech = new DifferentialMechanism(talonLeft.getTalon(), talonRight.getTalon(), DiffyConstants.MOTORS_ALIGNED);

        // talonRight.getActuals()

        talonLeft.setConfigCurrentPositionAsZero();
        talonRight.setConfigCurrentPositionAsZero();

        // diffyMech.applyConfigs();

        setDefaultCommand(
                runOnce(() ->
                {
                    // PositionVoltage tiltPosition = new PositionVoltage(0.0);
                    // PositionVoltage twistPositionDutyCycle = new PositionVoltage(0.0);
                    // diffyMech.setControl(tiltPosition, twistPositionDutyCycle);
                    // diffyMech.setNeutralOut();
                    talonLeft.setTargetCoast();
                    talonRight.setTargetCoast();
                }).withName(getName() + "Hold 0"));

        SmartDashboard.putData("Diffy Go To Min 0", goToMin(Rotations.of(0)));
        SmartDashboard.putData("Diffy Go To Mid 0", goToMid(Rotations.of(0)));
        SmartDashboard.putData("Diffy Go To Max 0", goToMax(Rotations.of(0)));

    }

    @Override
    public void periodic()
    {
        super.periodic();
        talonLeft.readInputs();
        talonRight.readInputs();

        double timestamp = Timer.getFPGATimestamp();
        // servoMotor.readInputs();

        // var state = diffyMech.getMechanismState();
        // switch (state)
        // {
        // case Disabled:
        // var reason = diffyMech.getDisabledReason();
        // System.out.println("Diffy Disabled: " + reason.toString());
        // break;
        // case RequiresUserAction:
        // var action = diffyMech.getRequiresUserReason();
        // System.out.println("Diffy RequiresUserAction: " + action.toString());
        // break;
        // case OK:
        // default:
        // break;
        // }
        var actuals1 = talonLeft.getActuals().getAngle();
        var actuals2 = talonRight.getActuals().getAngle();

        Logger.recordOutput(getName() + "/ActualLeft", actuals1.in(Rotations));
        Logger.recordOutput(getName() + "/ActualRight", actuals2.in(Rotations));
        Logger.recordOutput(getName() + "/ActualTilt", getTiltAngle(actuals1, actuals2).in(Rotations));
        Logger.recordOutput(getName() + "/ActualTwist", getTwistAngle(actuals1, actuals2).in(Rotations));

        Logger.recordOutput(getName() + "/PeriodicMS", (Timer.getFPGATimestamp() - timestamp) * 1000.0);
    }

    public void setTarget(Angle tilt, Angle twist)
    {
        if (tilt.lt(DiffyConstants.MIN_TILT))
        {
            tilt = DiffyConstants.MIN_TILT;
        }
        else if (tilt.gt(DiffyConstants.MAX_TILT))
        {
            tilt = DiffyConstants.MAX_TILT;
        }

        Logger.recordOutput(getName() + "/TargetTilt", tilt.in(Rotations));
        Logger.recordOutput(getName() + "/TargetTwist", twist.in(Rotations));

        Angle leftPos = getLeftPosition(tilt, twist);
        Angle rightPos = getRightPosition(tilt, twist);

        talonLeft.setTargetAngle(leftPos);
        talonRight.setTargetAngle(rightPos);
    }

    public Angle getLeftPosition(Angle tilt, Angle twist)
    {
        return tilt.plus(twist.times(DiffyConstants.GEAR_RATIO_TWIST));
    }

    public Angle getRightPosition(Angle tilt, Angle twist)
    {
        return tilt.minus(twist.times(DiffyConstants.GEAR_RATIO_TWIST));
    }

    public Angle getTwistAngle(Angle left, Angle right)
    {
        return left.minus(right).times(DiffyConstants.GEAR_RATIO_TWIST).div(2);
    }

    public Angle getTiltAngle(Angle left, Angle right)
    {
        return left.plus(right).div(2);
    }

    public Command goTo(Supplier<Angle> tilt, Supplier<Angle> twist)
    {
        return run(() ->
        {
            setTarget(tilt.get(), twist.get());
        }).withName(getName() + " Go To");
    }

    public Command goTo(Angle tilt, Angle twistAngle)
    {
        return run(() ->
        {
            setTarget(tilt, twistAngle);
        }).withName(getName() + " Go To");
    }

    public Command goToMin(Angle twistAngle)
    {
        return run(() ->
        {
            setTarget(DiffyConstants.MIN_TILT, twistAngle);
        }).withName(getName() + " Go To Min");
    }

    public Command goToMid(Angle twistAngle)
    {
        return run(() ->
        {
            setTarget(DiffyConstants.MIN_TILT.plus(DiffyConstants.MAX_TILT).div(2), twistAngle);
        }).withName(getName() + " Go To Mid");
    }

    public Command goToMax(Angle twistAngle)
    {
        return run(() ->
        {
            setTarget(DiffyConstants.MAX_TILT, twistAngle);
        }).withName(getName() + " Go To Max");
    }

    public Command joystickControl(DoubleSupplier tiltJoystick, DoubleSupplier twistJoystick)
    {
        return run(() ->
        {
            Angle tilt = DiffyConstants.MIN_TILT.plus(
                    DiffyConstants.MAX_TILT.minus(DiffyConstants.MIN_TILT).times((tiltJoystick.getAsDouble() + 1.0) / 2.0));
            Angle twist = Degrees.of(360.0).times(twistJoystick.getAsDouble());

            setTarget(tilt, twist);
        }).withName(getName() + " Joystick Control");
    }

}