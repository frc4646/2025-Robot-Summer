package frc.lib.motor;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.InchesPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.TalonFXS;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.lib.util.DistanceAngleConverter;

/**
 * Container class to hold the {@link StatusSignal}s for the Talons
 */
public class TalonStatusSignals
{
    protected StatusSignal<Angle> positionSignal;
    protected StatusSignal<AngularVelocity> velocitySignal;
    protected StatusSignal<Voltage> voltageSignal;
    protected StatusSignal<Current> currentStatorSignal;
    protected StatusSignal<Current> currentSupplySignal;
    protected StatusSignal<Boolean> forwardSoftLimit;
    protected StatusSignal<Boolean> reverseSoftLimit;

    protected final BaseStatusSignal[] signals;

    /**
     * Constructor for Signals that initializes the status signals from a TalonFX.
     *
     * @param talon
     *            the TalonFX motor controller to get the signals from
     */
    public TalonStatusSignals(TalonFX talon)
    {
        this.positionSignal = talon.getPosition();
        this.velocitySignal = talon.getVelocity();
        this.voltageSignal = talon.getMotorVoltage();
        this.currentStatorSignal = talon.getStatorCurrent();
        this.currentSupplySignal = talon.getSupplyCurrent();
        this.forwardSoftLimit = talon.getFault_ForwardSoftLimit();
        this.reverseSoftLimit = talon.getFault_ReverseSoftLimit();

        signals = new BaseStatusSignal[]
        {
                positionSignal,
                velocitySignal,
                voltageSignal,
                currentStatorSignal,
                currentSupplySignal,
                forwardSoftLimit,
                reverseSoftLimit
        };
    }

    /**
     * Constructor for Signals that initializes the status signals from a TalonFXS.
     *
     * @param talon
     *            the TalonFXS motor controller to get the signals from
     */
    public TalonStatusSignals(TalonFXS talon)
    {
        this.positionSignal = talon.getPosition();
        this.velocitySignal = talon.getVelocity();
        this.voltageSignal = talon.getMotorVoltage();
        this.currentStatorSignal = talon.getStatorCurrent();
        this.currentSupplySignal = talon.getSupplyCurrent();
        this.forwardSoftLimit = talon.getFault_ForwardSoftLimit();
        this.reverseSoftLimit = talon.getFault_ReverseSoftLimit();

        signals = new BaseStatusSignal[]
        {
                positionSignal,
                velocitySignal,
                voltageSignal,
                currentStatorSignal,
                currentSupplySignal,
                forwardSoftLimit,
                reverseSoftLimit
        };
    }

    /**
     * Constructor for Signals that initializes the status signals from individual StatusSignal instances.
     *
     * @param positionSignal
     *            the StatusSignal for position
     * @param velocitySignal
     *            the StatusSignal for velocity
     * @param voltageSignal
     *            the StatusSignal for voltage
     * @param currentStatorSignal
     *            the StatusSignal for stator current
     * @param currentSupplySignal
     *            the StatusSignal for supply current
     * @param forwardSoftLimit
     *            the StatusSignal for forward soft limit
     * @param reverseSoftLimit
     *            the StatusSignal for reverse soft limit
     */
    public TalonStatusSignals(StatusSignal<Angle> positionSignal,
            StatusSignal<AngularVelocity> velocitySignal,
            StatusSignal<Voltage> voltageSignal,
            StatusSignal<Current> currentStatorSignal,
            StatusSignal<Current> currentSupplySignal,
            StatusSignal<Boolean> forwardSoftLimit,
            StatusSignal<Boolean> reverseSoftLimit)
    {
        this.positionSignal = positionSignal;
        this.velocitySignal = velocitySignal;
        this.voltageSignal = voltageSignal;
        this.currentStatorSignal = currentStatorSignal;
        this.currentSupplySignal = currentSupplySignal;
        this.forwardSoftLimit = forwardSoftLimit;
        this.reverseSoftLimit = reverseSoftLimit;

        signals = new BaseStatusSignal[]
        {
                positionSignal,
                velocitySignal,
                voltageSignal,
                currentStatorSignal,
                currentSupplySignal,
                forwardSoftLimit,
                reverseSoftLimit
        };
    }

    /**
     * Gets the array of {@link BaseStatusSignal} for the TalonFX.
     * 
     * @return an array of BaseStatusSignal containing the status signals
     */
    public BaseStatusSignal[] get()
    {
        return new BaseStatusSignal[]
        {
                positionSignal,
                velocitySignal,
                voltageSignal,
                currentStatorSignal,
                currentSupplySignal,
                forwardSoftLimit,
                reverseSoftLimit
        };
    }

    /**
     * Helper function that updates the sensors from the signals.
     *
     * @param sensors
     *            the MotorSensorsAutoLogged instance to update
     * @param signals
     *            the Signals instance containing the status signals
     */
    public void updateSensorsFromSignals(MotorActualsAutoLogged sensors, DistanceAngleConverter converter)
    {
        Angle position = positionSignal.getValue();
        sensors.positionRotations = position.in(Rotations);
        sensors.positionInches = converter.toDistance(position).in(Inches);

        AngularVelocity velocity = velocitySignal.getValue();
        sensors.velocityRotationsPerSecond = velocity.in(RotationsPerSecond);
        sensors.velocityInchesPerSecond = converter.toLinearVelocity(velocity).in(InchesPerSecond);

        sensors.appliedVolts = voltageSignal.getValue().in(Volts);
        sensors.currentStatorAmps = currentStatorSignal.getValue().in(Amps);
        sensors.currentSupplyAmps = currentSupplySignal.getValue().in(Amps);

        sensors.softLimitForward = forwardSoftLimit.getValue();
        sensors.softLimitReverse = reverseSoftLimit.getValue();

    }

}