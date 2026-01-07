package frc.robot.subsystems.DoubleArm;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Pound;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.wpilibj.RobotBase;
import frc.lib.factories.CANcoderFactory;
import frc.lib.servomotor.ServoMotorConfig.ServoMotorConfigFX;
import frc.lib.servomotor.motors.ServoMotorTalonFX;
import frc.lib.servomotor.motors.sim.ServoMotorTalonFXSim;
import frc.lib.util.CANDeviceId;
import frc.lib.util.UnitsMath;
import frc.robot.configuration.Constants;

public class DoubleArmConstants
{
    public static final String NAME = "DoubleArm";

    public static final CANDeviceId TALON_LOWER_CAN_ID = Constants.CAN.DOUBLE_ARM_LOWER;
    public static final CANDeviceId CANCODER_LOWER_CAN_ID = Constants.CAN.DOUBLE_ARM_LOWER_CANCODER;
    public static final CANDeviceId TALON_UPPER_CAN_ID = Constants.CAN.DOUBLE_ARM_UPPER;
    public static final CANDeviceId CANCODER_UPPER_CAN_ID = Constants.CAN.DOUBLE_ARM_UPPER_CANCODER;

    public static final Angle REVERSE_MIN_POSITION = Degrees.of(-180.0);
    public static final Angle FORWARD_MAX_POSITION = Degrees.of(180.0);
    public static final Angle POSITION_TOLERANCE = Degrees.of(2.0);

    public static final Angle ZERO_POSITION_OFFSET = Rotations.of(0.255); // from Phoenix Tuner

    /**
     * Motor shaft to sensor gear ratio. > 1 if sensor is slower than the motor.
     */
    public static final double GEAR_RATIO = 23.0;

    public static final Distance ARM_LENGTH_LOWER = Inches.of(14.0);
    public static final Distance ARM_LENGTH_UPPER = Inches.of(14.0);

    // CAD measured center of mass
    public static final Mass CG_MASS = Pound.of(5.0);
    public static final Distance CG_DISTANCE = Inches.of(14.0);
    public static final MomentOfInertia MOMENT_OF_INERTIA = UnitsMath.CalcMomentOfInertia(CG_MASS, CG_DISTANCE);

    public static final Pose3d ORIGIN = new Pose3d(
            Inches.of(-12.0),
            Inches.of(0.0),
            Inches.of(12),
            new Rotation3d(Degrees.zero(), Degrees.of(90.0), Degrees.zero()));

    protected static ServoMotorTalonFX getServoMotorLower()
    {
        if (RobotBase.isReal())
        {
            return new ServoMotorTalonFX(getServoConfigLower());
        }
        else
        {
            return new ServoMotorTalonFXSim(getServoConfigLower());
        }
    }

    private static CANcoderConfiguration getCANCoderConfigLower()
    {
        CANcoderConfiguration config = CANcoderFactory.makeDefaultConfig(ZERO_POSITION_OFFSET);
        // Fix the orientation
        config.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive;
        return config;
    }

    private static ServoMotorConfigFX getServoConfigLower()
    {
        ServoMotorConfigFX config = new ServoMotorConfigFX(NAME + "Lower", TALON_LOWER_CAN_ID)
                .withCANcoder(CANCODER_LOWER_CAN_ID, getCANCoderConfigLower(), GEAR_RATIO, 1.0)
                // .withGearRatio(GEAR_RATIO)
                .withSoftLimits(REVERSE_MIN_POSITION, FORWARD_MAX_POSITION);

        config.motorConfig.Slot0.kP = 150.0;
        config.motorConfig.Slot0.GravityType = GravityTypeValue.Arm_Cosine;

        config.motorConfig.MotionMagic.withMotionMagicCruiseVelocity(RotationsPerSecond.of(1));
        config.motorConfig.MotionMagic.withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(5));

        // Fix the orientation
        config.motorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        config.momentOfInertia = MOMENT_OF_INERTIA;

        return config;
    }

    protected static ServoMotorTalonFX getServoMotorUpper()
    {
        if (RobotBase.isReal())
        {
            return new ServoMotorTalonFX(getServoConfigUpper());
        }
        else
        {
            return new ServoMotorTalonFXSim(getServoConfigUpper());
        }
    }

    private static CANcoderConfiguration getCANCoderConfigUpper()
    {
        CANcoderConfiguration config = CANcoderFactory.makeDefaultConfig(ZERO_POSITION_OFFSET);
        // Fix the orientation
        config.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive;
        return config;
    }

    private static ServoMotorConfigFX getServoConfigUpper()
    {
        ServoMotorConfigFX config = new ServoMotorConfigFX(NAME + "Upper", TALON_UPPER_CAN_ID)
                .withCANcoder(CANCODER_UPPER_CAN_ID, getCANCoderConfigUpper(), GEAR_RATIO, 1.0);
        // .withGearRatio(GEAR_RATIO)
        // .withSoftLimits(REVERSE_MIN_POSITION, FORWARD_MAX_POSITION);

        config.motorConfig.Slot0.kP = 150.0;
        config.motorConfig.Slot0.GravityType = GravityTypeValue.Arm_Cosine;

        config.motorConfig.MotionMagic.withMotionMagicCruiseVelocity(RotationsPerSecond.of(1));
        config.motorConfig.MotionMagic.withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(5));

        // Fix the orientation
        config.motorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        config.momentOfInertia = MOMENT_OF_INERTIA;

        return config;
    }
}
