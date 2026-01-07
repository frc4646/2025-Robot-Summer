// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.Roller;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;

import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.RobotBase;
import frc.lib.servomotor.ServoMotorConfig.ServoMotorConfigFX;
import frc.lib.servomotor.motors.ServoMotorTalonFX;
import frc.lib.servomotor.motors.sim.ServoMotorTalonFXSim;
import frc.lib.util.CANDeviceId;
import frc.robot.configuration.Constants;

/** Add your docs here. */
public final class RollerConstants
{
    private static final CANDeviceId MOTOR_ID = Constants.CAN.ROLLER;

    public static final double GEAR_RATIO = 32.0 / 14.0;

    /** Radius (not diameter) of the output roller. */
    public static final Distance ROLLER_RADIUS = Inches.of(1.0);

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

    public static final ServoMotorConfigFX getServoConfig()
    {
        var ServoConfig = new ServoMotorConfigFX("Roller", MOTOR_ID, ROLLER_RADIUS)
                .withGearRatio(GEAR_RATIO);
        ServoConfig.motorConfig.Slot0.kG = 0;
        ServoConfig.motorConfig.Slot0.kS = 0.18;
        ServoConfig.motorConfig.Slot0.kV = 0.135;
        ServoConfig.motorConfig.Slot0.kA = 0.0001 * 12.0;
        ServoConfig.motorConfig.Slot0.kP = 3.0;

        ServoConfig.motorConfig.MotionMagic.withMotionMagicCruiseVelocity(RotationsPerSecond.of(80));
        ServoConfig.motorConfig.MotionMagic.withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(800));

        return ServoConfig;
    }
}
