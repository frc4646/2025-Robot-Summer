package frc.robot.subsystems.DiffyWrist;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Pound;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Seconds;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.units.measure.MomentOfInertia;
import frc.lib.servomotor.ServoMotorConfig.ServoMotorConfigFX;
import frc.lib.util.CANDeviceId;
import frc.lib.util.UnitsMath;
import frc.robot.Robot;
import frc.robot.configuration.Constants;

public class DiffyConstants
{
    public static final String NAME = "Diffy";

    public static final CANDeviceId LEFT_CAN_ID = Constants.CAN.DIFFY_LEFT;
    public static final CANDeviceId RIGHT_CAN_ID = Constants.CAN.DIFFY_RIGHT;

    public static final Angle REVERSE_MIN_POSITION = Degrees.of(-180.0);
    public static final Angle FORWARD_MAX_POSITION = Degrees.of(180.0);
    public static final Angle POSITION_TOLERANCE = Degrees.of(2.0);

    public static final Angle ZERO_POSITION_OFFSET = Rotations.of(0.255); // from Phoenix Tuner

    /**
     * Motor shaft to sensor gear ratio. > 1 if sensor is slower than the motor.
     */
    public static final double GEAR_RATIO_TILT = 23.0;
    public static final double GEAR_RATIO_TWIST = 44.0 / 50.0;

    public static final boolean MOTORS_ALIGNED = false;

    public static final Distance ARM_LENGTH = Inches.of(18.0);

    // CAD measured center of mass
    public static final Mass CG_MASS = Pound.of(5.0);
    public static final Distance CG_DISTANCE = Inches.of(14.0);
    public static final MomentOfInertia MOMENT_OF_INERTIA = UnitsMath.CalcMomentOfInertia(CG_MASS, CG_DISTANCE);

    public static final Pose3d ORIGIN = new Pose3d(
            Inches.of(-12.0),
            Inches.of(0.0),
            Inches.of(12),
            new Rotation3d(Degrees.zero(), Degrees.of(90.0), Degrees.zero()));

    public static final Angle MIN_TILT = Rotations.of(0.0);

    public static final Angle MAX_TILT = Rotations.of(.5);

    // protected static ServoMotorTalonFX getServoMotor()
    // {
    // if (RobotBase.isReal())
    // {
    // return new ServoMotorTalonFX(getServoConfig());
    // }
    // else
    // {
    // return new ServoMotorTalonFXSim(getServoConfig());
    // }
    // }

    // private static CANcoderConfiguration getCANCoderConfig()
    // {
    // CANcoderConfiguration config = CANcoderFactory.makeDefaultConfig(ZERO_POSITION_OFFSET);
    // // Fix the orientation
    // config.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive;
    // return config;
    // }

    protected static ServoMotorConfigFX getServoConfigLeft()
    {
        return getServoConfig("L", LEFT_CAN_ID, InvertedValue.Clockwise_Positive);
    }

    protected static ServoMotorConfigFX getServoConfigRight()
    {
        return getServoConfig("R", RIGHT_CAN_ID, InvertedValue.CounterClockwise_Positive);
    }

    private static ServoMotorConfigFX getServoConfig(String side, CANDeviceId canId, InvertedValue inverted)
    {
        ServoMotorConfigFX config = new ServoMotorConfigFX(NAME + side, canId).withGearRatio(GEAR_RATIO_TILT);
        // .withSoftLimits(REVERSE_MIN_POSITION, FORWARD_MAX_POSITION);

        config.motorConfig.Slot0.kP = 10;

        config.motorConfig.CurrentLimits = new CurrentLimitsConfigs()
                .withSupplyCurrentLimitEnable(Robot.isReal())
                .withSupplyCurrentLimit(Amps.of(5))
                .withSupplyCurrentLowerTime(Seconds.of(1))
                .withSupplyCurrentLowerLimit(Amps.of(5))
                .withStatorCurrentLimitEnable(Robot.isReal())
                .withStatorCurrentLimit(Amps.of(10));

        // // Fix the orientation
        config.motorConfig.MotorOutput.Inverted = inverted;
        config.motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        config.motorConfig.Slot0.kP = 30;
        config.motorConfig.Slot0.kD = 0.5;

        config.motorConfig.MotionMagic.withMotionMagicCruiseVelocity(RotationsPerSecond.of(2));
        config.motorConfig.MotionMagic.withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(6));

        // config.motorConfig.DifferentialSensors.DifferentialSensorSource = DifferentialSensorSourceValue.RemoteTalonFX_Diff;
        // config.motorConfig.DifferentialSensors.DifferentialTalonFXSensorID = RIGHT_CAN_ID.getId();

        config.momentOfInertia = MOMENT_OF_INERTIA;

        return config;
    }
}
