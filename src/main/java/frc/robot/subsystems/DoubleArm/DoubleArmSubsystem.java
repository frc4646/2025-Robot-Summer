package frc.robot.subsystems.DoubleArm;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.servomotor.ServoMotorSubsystem;
import frc.lib.servomotor.ServoMotorViz;
import frc.lib.servomotor.ServoMotorViz.VizConfig;
import frc.lib.servomotor.motors.ServoMotorTalonFX;
import frc.lib.util.InverseKinematics;
import frc.robot.RobotState;

/**
 * Subsystem for controlling a double-jointed arm using two servo motors.
 * Includes commands for moving the arm to specific positions using inverse kinematics.
 * Extends the SubsystemBase class and contains two ServoMotorSubsystems with ServoMotorTalonFX motors.
 * 
 * NOTE: This assumes that the upper arm rotation rotates along with the lower arm, not as a virtual 4 bar linkage.
 * So if the lower arm is at 30 degrees and the upper arm is at 20 degrees, the upper arm is actually at 50 degrees from
 * horizontal.
 */
public class DoubleArmSubsystem extends SubsystemBase
{

    ServoMotorSubsystem<ServoMotorTalonFX> armLower;
    ServoMotorSubsystem<ServoMotorTalonFX> armUpper;

    private RobotState robotState;
    private Translation2d positionCmd;

    protected ServoMotorViz vizLower;
    protected ServoMotorViz vizUpper;

    private final InverseKinematics invKinematics;
    private Pair<Distance, Distance> kinematicCmd;
    private boolean elbowDown = true;

    public DoubleArmSubsystem(RobotState robotState)
    {
        armLower = new ServoMotorSubsystem<ServoMotorTalonFX>(DoubleArmConstants.getServoMotorLower());
        armUpper = new ServoMotorSubsystem<ServoMotorTalonFX>(DoubleArmConstants.getServoMotorUpper());

        this.robotState = robotState;

        invKinematics = new InverseKinematics(DoubleArmConstants.ARM_LENGTH_LOWER, DoubleArmConstants.ARM_LENGTH_UPPER);
        kinematicCmd = Pair.of(Inches.zero(), Inches.zero());

        // setCurrentPositionAsZero();

        // set default command to save current position, then hold it
        // setDefaultCommand(Commands.runOnce(() ->
        // {
        // positionCmd = getActuals().getAngle();
        // }).andThen(getServoCommands().setTargetAngle(() -> positionCmd))
        // .withName(getName() + " Maintain Current (default)"));

        vizLower = ServoMotorViz.addPivot(getName() + "Lower",
                DoubleArmConstants.ORIGIN,
                () -> armLower.getActuals().getAngle(),
                new VizConfig(Color.kRed, Degrees.zero(), DoubleArmConstants.ARM_LENGTH_LOWER));

        vizUpper = ServoMotorViz.addPivot(getName() + "Upper",
                vizLower.getMechanism(),
                () -> armUpper.getActuals().getAngle(),
                new VizConfig(Color.kBlue, Degrees.zero(), DoubleArmConstants.ARM_LENGTH_UPPER));

        for (double x = -24.0; x <= 24.0; x += 4.0)
        {
            for (double y = 0.0; y <= 24.0; y += 4.0)
            {
                try
                {
                    var angles = invKinematics.get(Inches.of(x), Inches.of(y), false);
                    var msg = String.format(
                            "%.1f %.1f %.1f %.1f",
                            x, y,
                            angles.getFirst().in(Degrees), angles.getSecond().in(Degrees));
                    System.out.println(msg);
                } catch (Exception e)
                {
                    // ignore
                }
            }
        }
    }

    @Override
    public void periodic()
    {
        armLower.periodic();
        armUpper.periodic();

        // update the global robot state
        // robotState.arm.setAngle(getActuals().getAngle());

        vizLower.update();
        vizUpper.update();

        Logger.recordOutput(DoubleArmConstants.NAME + "/Kinematics/X", kinematicCmd.getFirst());
        Logger.recordOutput(DoubleArmConstants.NAME + "/Kinematics/Y", kinematicCmd.getSecond());
        Logger.recordOutput(DoubleArmConstants.NAME + "/Kinematics/ElbowUp", elbowDown);
        Logger.recordOutput(DoubleArmConstants.NAME + "/Kinematics/Lower", armLower.getTargets().getAngle());
        Logger.recordOutput(DoubleArmConstants.NAME + "/Kinematics/Upper", armUpper.getTargets().getAngle());
    }

    /**
     * Manually set the target angles for the lower and upper arms.
     * 
     * @param lower
     * @param upper
     * @return
     */
    public Command setTarget(Angle lower, Angle upper)
    {
        return Commands.parallel(
                armLower.getServoCommands().setTargetAngle(() -> lower),
                armUpper.getServoCommands().setTargetAngle(() -> upper))
                .withName(getName() + " Set Target " + lower + ", " + upper);
    }

    /**
     * Given x and y coordinates, set the target angles for the lower and upper arms to reach that position.
     * Uses inverse kinematics for a 2-link planar arm.
     * 
     * @param x
     * @param y
     * @param invert
     *            If true, use the "elbow down" configuration; otherwise, use "elbow up".
     * @return
     */
    public Command setTarget(Distance x, Distance y, boolean invert)
    {
        return run(() ->
        {
            kinematicCmd = Pair.of(x, y);
            elbowDown = invert;
            var angles = invKinematics.get(x, y, invert);
            armLower.getServoMotor().setTargetAngle(angles.getFirst());
            armUpper.getServoMotor().setTargetAngle(angles.getSecond());
        });
    }

    /**
     * Given a 2D position, set the target angles for the lower and upper arms to reach that position.
     * Uses inverse kinematics for a 2-link planar arm.
     * 
     * @param position
     *            The target position in meters.
     * @param invert
     *            If true, use the "elbow down" configuration; otherwise, use "elbow up".
     * @return
     */
    public Command setTarget(Translation2d position, boolean invert)
    {
        return Commands.run(() ->
        {
            kinematicCmd = Pair.of(position.getMeasureX(), position.getMeasureY());
            elbowDown = invert;
            var angles = invKinematics.get(position, invert);
            setTarget(angles.getFirst(), angles.getSecond());
        });
    }
}
