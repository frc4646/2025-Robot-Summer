package frc.robot.subsystems.Elevator;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.InchesPerSecond;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Second;

import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.wpilibj.RobotBase;
import frc.lib.servomotor.ServoMotorConfig.ServoMotorConfigFX;
import frc.lib.servomotor.motors.ServoMotorTalonFX;
import frc.lib.servomotor.motors.sim.ServoMotorTalonFXSim;
import frc.lib.util.CANDeviceId;
import frc.robot.configuration.Constants;

public final class ElevatorConstants
{
    public static final String NAME = "Elevator";

    public static final CANDeviceId MOTOR_ID = Constants.CAN.ELEVATOR_LEADER;
    public static final CANDeviceId FOLLOWER_ID = Constants.CAN.ELEVATOR_FOLLOWER;

    public static final Angle ZERO_OFFSET = Units.Rotations.of(0);

    public static final Distance MIN_POSITION = Units.Inches.of(0.0);
    public static final Distance MAX_POSITION = Units.Inches.of(82.0);
    public static final Distance POSITION_TOLERANCE = Units.Inches.of(1);
    public static final Distance HOMING_RANGE = Units.Inches.of(2.0);
    public static final Distance HOMING_RANGE_TOLERANCE = Units.Inches.of(4.0);

    public static final int STABILITY_CYCLE_COUNT = 3;
    public static final LinearVelocity AT_BOTTOM_SPEED = InchesPerSecond.of(.5);

    /**
     * Sensor to Mechanism gear ratio. > 1 if mechanism is slower than sensor.
     */
    private static final double GEAR_RATIO = 48.0 / 14.0;

    /** Radius (not diameter) of the output roller. */
    private static final Distance ROLLER_RADIUS = Units.Inches.of(.85);

    public static final LinearVelocity defaultMotionMagicVelocity = InchesPerSecond.of(185);
    public static final LinearAcceleration defaultMotionMagicAccel = InchesPerSecond.per(Second).of(800);
    public static final LinearVelocity defaultMotionMagicVelocityDown = InchesPerSecond.of(120);
    public static final LinearAcceleration defaultMotionMagicAccelDown = InchesPerSecond.per(Second).of(500);
    public static final LinearVelocity slowMotionMagicVelocity = InchesPerSecond.of(5.5);
    public static final LinearAcceleration slowMotionMagicAccel = InchesPerSecond.per(Second).of(160);
    public static final LinearVelocity algaeMotionMagicVelocity = InchesPerSecond.of(80);
    public static final LinearAcceleration algaeMotionMagicAccel = InchesPerSecond.per(Second).of(200);

    // public static final Mass CG_MASS = Pound.of(15.0);servo
    // public static final Distance CG_DISTANCE = Inches.of(14.0);
    public static final MomentOfInertia MOMENT_OF_INERTIA = KilogramSquareMeters.of(.0005);

    public static final Pose3d ORIGIN = new Pose3d(
            Inches.of(0.0),
            Inches.of(0.0),
            Inches.of(2),
            new Rotation3d(Degrees.zero(), Degrees.of(90.0), Degrees.zero()));

    // public static final Velocity<LinearAccelerationUnit> slowMotionMagicJerk;
    public static final Distance SLOT_1_HEIGHT_MAX = Inches.of(20);

    protected static ServoMotorTalonFX getServoMotor()
    {
        if (RobotBase.isReal())
        {
            return new ServoMotorTalonFX(getServoConfig());
        }
        else
        {
            return new ServoMotorTalonFXSim(getServoConfig());
        }
    }

    private static ServoMotorConfigFX getServoConfig()
    {
        ServoMotorConfigFX config = new ServoMotorConfigFX("Elevator", MOTOR_ID, ROLLER_RADIUS)
                // .withSoftLimits(MIN_POSITION, MAX_POSITION, POSITION_TOLERANCE)
                .withFollower(FOLLOWER_ID, InvertedValue.Clockwise_Positive)
                .withGearRatio(GEAR_RATIO);

        config.motorConfig.SoftwareLimitSwitch.withForwardSoftLimitEnable(false)
                .withReverseSoftLimitEnable(false);

        config.motorConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        // configure a hardware reverse limit switch with auto reseting position when triggered
        config.motorConfig.HardwareLimitSwitch
                .withForwardLimitEnable(false)
                .withReverseLimitEnable(false);

        // In a Position motion profile, the gains should be configured as follows:
        // kG - output to overcome gravity (output)
        // kS - output to overcome static friction (output)
        // kV - output per unit of requested velocity (output/rps)
        // kA - unused, as there is no target acceleration
        // kP - output per unit of error in position (output/rotation)
        // kI - output per unit of integrated error in position (output/(rotation*s))
        // kD - output per unit of error derivative in position (output/rps)
        config.motorConfig.Slot0.kG = 1.0;
        config.motorConfig.Slot0.kS = 0.0;
        config.motorConfig.Slot0.kV = 0.12362390233454702;
        config.motorConfig.Slot0.kA = 0.0030501808214;
        config.motorConfig.Slot0.kP = 4.35;
        config.motorConfig.Slot0.kI = 0.0;
        config.motorConfig.Slot0.kD = 0.097;
        config.motorConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static;

        // close to bottom
        config.motorConfig.Slot1.kG = 0.14;
        config.motorConfig.Slot1.kS = 0.0;
        config.motorConfig.Slot1.kV = 0.12362390233454702;
        config.motorConfig.Slot1.kA = 0.0030501808214;
        config.motorConfig.Slot1.kP = 18;
        config.motorConfig.Slot1.kI = 0.0;
        config.motorConfig.Slot1.kD = 0.3;
        config.motorConfig.Slot1.GravityType = GravityTypeValue.Elevator_Static;

        config.motorConfig.MotionMagic.withMotionMagicCruiseVelocity(config.converter.toAngularVelocity(defaultMotionMagicVelocity));
        config.motorConfig.MotionMagic.withMotionMagicAcceleration(config.converter.toAngularAcceleration(defaultMotionMagicAccel));

        // override the default current limits
        config.motorConfig.CurrentLimits.withStatorCurrentLimit(80.0);
        config.motorConfig.CurrentLimits.withSupplyCurrentLimit(70);

        config.momentOfInertia = MOMENT_OF_INERTIA;

        config.highTripCurrent = 30;

        return config;
    }
}