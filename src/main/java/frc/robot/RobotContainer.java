// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.Optional;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.lib.AutoModeSelector;
import frc.lib.servomotor.ServoMotorViz;
import frc.robot.commands.drive.DriveTeleop;
import frc.robot.configuration.Constants;
import frc.robot.configuration.DriverControlsXbox;
import frc.robot.configuration.OperatorControls;
import frc.robot.subsystems.LEDsSubsystem;
import frc.robot.subsystems.Swerve.CommandSwerveDrivetrain;
import frc.robot.subsystems.Swerve.Telemetry;
import frc.robot.subsystems.Swerve.TunerConstants;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer
{
    private final RobotState robotState;
    public static CommandSwerveDrivetrain SWERVE;
    private final LEDsSubsystem LEDS;

    private final Telemetry telemetry = new Telemetry(Constants.SWERVE.MaxSpeed);
    public static DriverControlsXbox CONTROLS_DRIVE;
    public static OperatorControls CONTROLS_OPERATOR;

    // private final ElevatorSubsystem ELEVATOR;
    // private final ArmSubsystem ARM;
    // private final PivotingElevator PIVOT;
    // private final DoubleArmSubsystem DOUBLE_ARM;
    // private final DevelopmentSubsystem DEV_SYSTEM;
    // private final DiffySubsystem DIFFY;

    // misc
    private static boolean mIsOnRedAlliance = false;
    public AutoModeSelector autoModeSelector;
    boolean lastAllianceWasRed = false;

    /** The container for the robot. Contains subsystems, OI devices, and commands. */
    public RobotContainer()
    {
        // Configure the trigger bindings
        robotState = new RobotState();
        LEDS = new LEDsSubsystem();

        SWERVE = TunerConstants.createDrivetrain(robotState);
        // ELEVATOR = new ElevatorSubsystem(robotState);
        // ARM = new ArmSubsystem(robotState);
        // PIVOT = new PivotingElevator(robotState);
        // DOUBLE_ARM = new DoubleArmSubsystem(robotState);
        // DEV_SYSTEM = new DevelopmentSubsystem(robotState);
        // DIFFY = new DiffySubsystem();

        CONTROLS_DRIVE = new DriverControlsXbox(robotState, SWERVE);
        CONTROLS_OPERATOR = new OperatorControls(robotState);

        // CONTROLS_OPERATOR.configureControls(ARM);
        // CONTROLS_OPERATOR.configureControls(ELEVATOR);
        // CONTROLS_OPERATOR.configureControls(PIVOT);
        // CONTROLS_OPERATOR.configureControls(DOUBLE_ARM);
        // CONTROLS_OPERATOR.configureControls(DEV_SYSTEM);
        // CONTROLS_OPERATOR.configureControls(DIFFY);

        autoModeSelector = new AutoModeSelector();

        SWERVE.registerTelemetry(telemetry::telemeterize);
        SWERVE.setDefaultCommand(new DriveTeleop());
    }

    public RobotState getRobotState()
    {
        return robotState;
    }

    public void updateOutputs()
    {
        robotState.update();

        ServoMotorViz.logRoot();
    }

    public void onEnable(boolean isAutonomous)
    {
        // set default commands
        LEDS.solidColor(Constants.LEDs.ENABLED_COLOR);

        if (isAutonomous)
        {
            // TODO set autonomous default commands
        }
        else
        {
            // TODO set teleop default commands
        }
    }

    public void onDisable()
    {
        LEDS.solidColor(Constants.LEDs.DISABLED_COLOR);
        autoModeSelector.reset();
        autoModeSelector.update();

    }

    public Command getAutonomousCommand()
    {
        Command autonomousCommand;

        Optional<Command> autoMode = autoModeSelector.getAutoMode();
        if (autoMode.isPresent())
        {
            // System.out.println("Set auto mode to: " + autoMode.get().getClass().toString());
            autonomousCommand = autoMode.get();
        }
        else
        {
            System.out.println("NO AUTO MODE SET");
            autonomousCommand = new WaitCommand(1);
        }

        // autonomousCommand = ARM.wiggle();

        return autonomousCommand;
    }

    public static boolean isOnRedAlliance()
    {
        return mIsOnRedAlliance;
    }

    public void disabledPeriodic()
    {
        var alliance = DriverStation.getAlliance();
        mIsOnRedAlliance = alliance.isPresent() && alliance.get() == Alliance.Red;

        // if auto changed, push the new path to dashboard
        if (autoModeSelector.update() || (lastAllianceWasRed != mIsOnRedAlliance))
        {
            // TODO publish path
            telemetry.publishPath(autoModeSelector.getPathPreview());
            lastAllianceWasRed = mIsOnRedAlliance;
        }

        // run each subsystem's disabled code
    }
}
