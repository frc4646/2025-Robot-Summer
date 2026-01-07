package frc.robot.configuration;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.Inches;

import java.util.HashMap;
import java.util.Map;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.util.Color;
import frc.lib.RobotIdentity;
import frc.lib.util.CANDeviceId;
import frc.robot.RobotState.GamePieceMode;

public final class Constants
{
    public static int CAN_TIMEOUT = 100;
    public static boolean IS_REPLAY;
    public static final double LOOP_TIME = 0.02;

    public static final GamePieceMode STARTING_GAME_PIECE_MODE = GamePieceMode.Coral;

    public static final String VISION_POSE_TOPIC = "fused_pose";
    public static final String VISION_SEESTAG_TOPIC = "cam0_has_detections";

    public static final class LEDs
    {
        public static final Color DISABLED_COLOR = Color.kRed;
        public static final Color ENABLED_COLOR = Color.kBlue;
    }

    public static final class SUBSYSTEM_ENABLED
    {
        public static final boolean ARM = false;
        public static final boolean ROLLER = false;
        public static final boolean ELEVATOR = false;
    }

    // CAN Device IDs and Busses
    public static final class CAN
    {
        public static final class NAMES
        {
            public static final String RIO = "rio"; // "rio" is built-in
            public static final String CANIVORE = "canivore";
        }

        public static final CANDeviceId ARM = new CANDeviceId(21, CAN.NAMES.RIO);
        public static final CANDeviceId ARM_CANCODER = new CANDeviceId(22, CAN.NAMES.RIO);

        public static final CANDeviceId ELEVATOR_LEADER = new CANDeviceId(14, CAN.NAMES.CANIVORE);
        public static final CANDeviceId ELEVATOR_FOLLOWER = new CANDeviceId(15, CAN.NAMES.CANIVORE);

        public static final CANDeviceId WRIST = new CANDeviceId(30, CAN.NAMES.RIO);
        public static final CANDeviceId WRIST_CANCODER = new CANDeviceId(31, CAN.NAMES.RIO);

        public static final CANDeviceId ROLLER = new CANDeviceId(16, CAN.NAMES.CANIVORE);

        public static final CANDeviceId DOUBLE_ARM_LOWER = new CANDeviceId(41, CAN.NAMES.RIO);
        public static final CANDeviceId DOUBLE_ARM_LOWER_CANCODER = new CANDeviceId(42, CAN.NAMES.RIO);
        public static final CANDeviceId DOUBLE_ARM_UPPER = new CANDeviceId(43, CAN.NAMES.RIO);
        public static final CANDeviceId DOUBLE_ARM_UPPER_CANCODER = new CANDeviceId(44, CAN.NAMES.RIO);

        public static final CANDeviceId DIFFY_LEFT = new CANDeviceId(36, "*");
        public static final CANDeviceId DIFFY_RIGHT = new CANDeviceId(37, "*");

    }

    // Swerve Limits and PID gains
    public static final class SWERVE
    {
        public static final double MaxAngularRateAccel = 13;
        public static final double MaxSpeedAccel = 10;
        public static final double MaxAngularRate = 5;
        public static final double MaxSpeed = 5; // OR
        // public static final double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(Units.MetersPerSecond);
        public static final double PID_ROTATION_KP = 4;
        public static final double PID_ROTATION_KI = 0;
        public static final double PID_ROTATION_KD = 0;
        public static final double PID_TRANSLATION_KP = 3;
        public static final double PID_TRANSLATION_KI = 0;
        public static final double PID_TRANSLATION_KD = 0;
        public static final AngularVelocity ROTATIONAL_RATE_DEADBAND = DegreesPerSecond.of(2);

        public static final double BRANCH_AUTO_MAX_SPEED = 0.1;
        public static final double BRANCH_AUTO_ANGLE_TARGET = 2.0;
        public static final double BRANCH_AUTO_DISTANCE_TARGET = 2.5;

        public static final Distance ROBOT_AND_BUMPERS_WIDTH = Inches.of(36.0);
        public static final Distance ROBOT_AND_BUMPERS_LENGTH = Inches.of(35.0);

    }

    public static final class FIELD
    {
        public static final Distance DISTANCE_FROM_BRANCH_IN = Inches.of(5.5);
    }

    public static final class ELEVATOR_ARM_POSITIONS
    {
        public static enum PositionTitle
        {
            ALGAE_HANDOFF,
            L1,
            L2,
            L3,
            L4,
            LOWER_ALGAE_GRAB,
            HIGHER_ALGAE_GRAB,
            NET_SCORING,
            START,
            STOW,
            REEF_APPROACH,
            ALGAE_STOW,
            PROCESSOR,
            GROUND_ALGAE,
            GROUND_HANDOFF;
        }

        public static final Angle ARM_RETRACT_TOLERANCE = Degrees.of(20.0);
        public static final Distance ARM_DEPLOY_ELEVATOR_TOLERANCE = Inches.of(20.0);

        public static final class Superstructure_Pose
        {
            public Distance elevatorHeight;
            public Angle armAngle;

            Superstructure_Pose(Distance elevatorHeight, Angle armAngle)
            {
                this.elevatorHeight = elevatorHeight;
                this.armAngle = armAngle;
            }

        }

        public static Map<PositionTitle, Superstructure_Pose> POSITION_MAP = new HashMap<>();
        static
        {
            if (RobotIdentity.instance == RobotIdentity.ALPHA)
            {
                POSITION_MAP.put(PositionTitle.ALGAE_HANDOFF, new Superstructure_Pose(Inches.of(0), Degrees.of(0)));
                POSITION_MAP.put(PositionTitle.L1, new Superstructure_Pose(Inches.of(0), Degrees.of(45)));
                POSITION_MAP.put(PositionTitle.L2, new Superstructure_Pose(Inches.of(16), Degrees.of(55)));
                POSITION_MAP.put(PositionTitle.L3, new Superstructure_Pose(Inches.of(34), Degrees.of(57)));
                POSITION_MAP.put(PositionTitle.L4, new Superstructure_Pose(Inches.of(68), Degrees.of(40)));
                POSITION_MAP.put(PositionTitle.LOWER_ALGAE_GRAB, new Superstructure_Pose(Inches.of(16), Degrees.of(50)));
                POSITION_MAP.put(PositionTitle.HIGHER_ALGAE_GRAB, new Superstructure_Pose(Inches.of(33), Degrees.of(55)));
                POSITION_MAP.put(PositionTitle.NET_SCORING, new Superstructure_Pose(Inches.of(81), Degrees.of(135)));
                POSITION_MAP.put(PositionTitle.START, new Superstructure_Pose(Inches.of(0), Degrees.of(96)));
                POSITION_MAP.put(PositionTitle.STOW, new Superstructure_Pose(Inches.of(0), Degrees.of(96)));
                POSITION_MAP.put(PositionTitle.ALGAE_STOW, new Superstructure_Pose(Inches.of(10), Degrees.of(90)));
                POSITION_MAP.put(PositionTitle.REEF_APPROACH, new Superstructure_Pose(Inches.of(4), Degrees.of(90)));
                POSITION_MAP.put(PositionTitle.PROCESSOR, new Superstructure_Pose(Inches.of(0), Degrees.of(45))); // TODO
                POSITION_MAP.put(PositionTitle.GROUND_ALGAE, new Superstructure_Pose(Inches.of(0), Degrees.of(0)));
                POSITION_MAP.put(PositionTitle.GROUND_HANDOFF, new Superstructure_Pose(Inches.of(0), Degrees.of(150)));
            }
            else
            {
                // TODO: tune these values
                POSITION_MAP.put(PositionTitle.ALGAE_HANDOFF, new Superstructure_Pose(Inches.of(3), Degrees.of(20)));
                POSITION_MAP.put(PositionTitle.L1, new Superstructure_Pose(Inches.of(0), Degrees.of(45)));
                POSITION_MAP.put(PositionTitle.L2, new Superstructure_Pose(Inches.of(15), Degrees.of(55)));
                POSITION_MAP.put(PositionTitle.L3, new Superstructure_Pose(Inches.of(28), Degrees.of(57)));
                POSITION_MAP.put(PositionTitle.L4, new Superstructure_Pose(Inches.of(56), Degrees.of(36)));
                POSITION_MAP.put(PositionTitle.LOWER_ALGAE_GRAB, new Superstructure_Pose(Inches.of(18), Degrees.of(37)));
                POSITION_MAP.put(PositionTitle.HIGHER_ALGAE_GRAB, new Superstructure_Pose(Inches.of(35), Degrees.of(37)));
                POSITION_MAP.put(PositionTitle.NET_SCORING, new Superstructure_Pose(Inches.of(70), Degrees.of(100)));
                POSITION_MAP.put(PositionTitle.START, new Superstructure_Pose(Inches.of(0), Degrees.of(90)));
                POSITION_MAP.put(PositionTitle.STOW, new Superstructure_Pose(Inches.of(2.0), Degrees.of(85)));
                POSITION_MAP.put(PositionTitle.ALGAE_STOW, new Superstructure_Pose(Inches.of(10), Degrees.of(90)));
                POSITION_MAP.put(PositionTitle.REEF_APPROACH, new Superstructure_Pose(Inches.of(9), Degrees.of(90)));
                POSITION_MAP.put(PositionTitle.PROCESSOR, new Superstructure_Pose(Inches.of(0), Degrees.of(50))); // TODO
                POSITION_MAP.put(PositionTitle.GROUND_ALGAE, new Superstructure_Pose(Inches.of(0), Degrees.of(0)));
            }
        }
    }
}
