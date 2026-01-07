package frc.robot;

import static edu.wpi.first.units.Units.Feet;
import static edu.wpi.first.units.Units.Meters;

import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.configuration.Constants;
import frc.robot.subsystems.Elevator.ElevatorConstants;

public class RobotStateViz
{
    // All lengths are in Meters

    private final LoggedMechanism2d robot = new LoggedMechanism2d(
            Constants.SWERVE.ROBOT_AND_BUMPERS_LENGTH.in(Meters),
            Feet.of(7).in(Meters), // 7 feet tall
            new Color8Bit(Color.kDarkGray));

    // 2d position of superstructure root on robot (x forward from back, y up off the bellypan)
    private final LoggedMechanismLigament2d elevatorMechanism;

    private final LoggedMechanismLigament2d armMechanism;

    public RobotStateViz()
    {
        // armRoot is the point where the arm rotates around
        LoggedMechanismRoot2d elevatorRoot = robot.getRoot(
                "Elevator Root",
                getXOffset(ElevatorConstants.ORIGIN.getMeasureX()).in(Meters),
                ElevatorConstants.ORIGIN.getMeasureZ().in(Meters));

        // armMechanism is the arm itself
        armMechanism = elevatorRoot.append(
                new LoggedMechanismLigament2d(
                        "Pivot",
                        .1, // ArmConstants.ARM_LENGTH.in(Meters),
                        0.0,
                        6,
                        new Color8Bit(Color.kFirstRed)));

        // armMechanism is the arm itself
        elevatorMechanism = armMechanism.append(
                new LoggedMechanismLigament2d(
                        "Elevator",
                        Meters.of(0.0).in(Meters),
                        0,
                        6,
                        new Color8Bit(Color.kGreen)));
    }

    public void update(Angle arm, Distance elevator)
    {

        // armPose3d = new Pose3d(
        // new Translation3d(),
        // new Rotation3d(Degrees.zero(), arm, Degrees.zero()));

        // // Order is important
        // // model_0 is arm
        // Logger.recordOutput("Pose3d/Robot", new Pose3d[]
        // {
        // armPose3d,
        // });

        // elevatorMechanism.setLength(elevator.in(Meters));
        // armMechanism.setAngle(arm.in(Degrees));

        // Logger.recordOutput("Mechanism2d/Robot", robot);
    }

    private static Distance getXOffset(Distance mechanismX)
    {
        return mechanismX.plus(Constants.SWERVE.ROBOT_AND_BUMPERS_LENGTH.div(2.0));
    }
}
