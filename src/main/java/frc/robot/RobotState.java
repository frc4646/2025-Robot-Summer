package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import frc.robot.configuration.Constants;

public class RobotState
{

    public final static double LOOKBACK_TIME = 1.0;

    private GamePieceMode gamePieceMode;

    public Elevator elevator;
    public Arm arm;
    public Examples examples;
    public FunnelRoller funnelRoller;
    public Swerve swerve;
    public boolean visionSeesTag;

    public ObjectDetection objectDetection;

    private RobotStateViz robotStateViz;

    public RobotState()
    {
        visionSeesTag = false;
        elevator = new Elevator();
        arm = new Arm();
        examples = new Examples();
        swerve = new Swerve();
        funnelRoller = new FunnelRoller();
        objectDetection = new ObjectDetection();

        robotStateViz = new RobotStateViz();
        gamePieceMode = Constants.STARTING_GAME_PIECE_MODE;
    }

    public enum GamePieceMode
    {
        Coral,
        Algae,
        Climb
    }

    /**
     * check to make sure superstructure (arm and elevator) is in scoring position, ignore if we are commanding it to
     * positions like stow and reef appraoch
     */
    public boolean atScoringPosition()
    {
        return elevator.getHeight().minus(elevator.getCommandedHeight()).abs(Inches) < 2;
    }

    public GamePieceMode getGamePieceMode()
    {
        return gamePieceMode;
    }

    /**
     * swap between coral and algae mode. Won't do anything if you're in climb mode
     */
    public void SwapGamePieceMode()
    {
        if (gamePieceMode == GamePieceMode.Coral)
        {
            gamePieceMode = GamePieceMode.Algae;
        }
        else if (gamePieceMode == GamePieceMode.Algae)
        {
            gamePieceMode = GamePieceMode.Coral;
        }
    }

    /**
     * if you aren't in climb mode enter climb mode, if you are in climb mode go to coral mode
     */
    public void SwapClimbMode()
    {

        if (gamePieceMode == GamePieceMode.Climb)
        {
            gamePieceMode = GamePieceMode.Coral;
        }
        else
        {
            gamePieceMode = GamePieceMode.Climb;
        }
    }

    public Command SelectModeCommand(Command coralCommand, Command algaeCommand)
    {
        return new ConditionalCommand(coralCommand, algaeCommand, () -> gamePieceMode == GamePieceMode.Coral);
    }

    public class Arm
    {
        private Angle angle;
        private Angle angleTarget;

        public Arm()
        {
            angle = Degrees.of(0.0);
            angleTarget = Degrees.of(0.0);
        }

        public void setAngle(Angle angle)
        {
            this.angle = angle;
        }

        public Angle getAngle()
        {
            return angle;
        }

        public void setTargetAngle(Angle angleTarget)
        {
            this.angleTarget = angleTarget;
        }

        public Angle getTargetAngle()
        {
            return angleTarget;
        }
    }

    // state for Elevator subsystem
    public class Elevator
    {
        private Distance height;
        private Distance heightCmd;

        private boolean hasZeroed;

        private boolean overrideAutoAlign;

        Elevator()
        {
            height = Inches.of(0.0);
            heightCmd = Inches.of(0.0);
            overrideAutoAlign = false;
            hasZeroed = false;
        }

        public void setHeight(Distance height)
        {
            this.height = height;
        }

        public Distance getHeight()
        {
            return height;
        }

        public void setOverrideAutoAlign(boolean override)
        {
            overrideAutoAlign = override;
        }

        public boolean getOverrideAutoAlign()
        {
            return overrideAutoAlign;
        }

        public void setCommandedHeight(Distance height)
        {
            this.heightCmd = height;
        }

        public Distance getCommandedHeight()
        {
            return heightCmd;
        }

        public void setHasZeroed(boolean hasZeroed)
        {
            this.hasZeroed = hasZeroed;
        }

        public boolean getHasZeroed()
        {
            return hasZeroed;
        }
    }

    public class Swerve
    {
        private Pose2d robotPose2d;
        private double speed;
        private boolean aligningToReef;

        Swerve()
        {
            robotPose2d = new Pose2d();
            speed = 0;
            aligningToReef = false;
        }

        public Pose2d getRobotPose()
        {
            return robotPose2d;
        }

        public void setAligningToReef(boolean aligningToReef)
        {
            this.aligningToReef = aligningToReef;
        }

        public boolean getAligningToReef()
        {
            return aligningToReef;
        }

        public double getSpeed()
        {
            return speed;
        }

        public void setSpeed(double speed)
        {
            this.speed = speed;
        }

        public void setRobotPose(Pose2d robotPose2d)
        {
            this.robotPose2d = robotPose2d;
            Logger.recordOutput("Target Pose", robotPose2d);
        }
    }

    public class ObjectDetection
    {
        private Pose2d pose;
        private double width;
        private double height;
        private double confidence;
        private double timestampPose_sec;
        private boolean isValid;

        ObjectDetection()
        {
            pose = new Pose2d();
            width = 0.0;
            height = 0.0;
            confidence = 0.0;
            timestampPose_sec = 0.0;
        }

        public Pose2d getPose()
        {
            return pose;
        }

        public void setPose(Pose2d pose)
        {
            this.pose = pose;
        }

        public double getWidth()
        {
            return width;
        }

        public void setWidth(double width)
        {
            this.width = width;
        }

        public double getHeight()
        {
            return height;
        }

        public void setHeight(double height)
        {
            this.height = height;
        }

        public double getConfidence()
        {
            return confidence;
        }

        public void setConfidence(double confidence)
        {
            this.confidence = confidence;
        }

        public double getTimestampPose_sec()
        {
            return timestampPose_sec;
        }

        public void setTimestampPose_sec(double timestampPose_sec)
        {
            this.timestampPose_sec = timestampPose_sec;
        }

        public boolean getIsValid()
        {
            return isValid;
        }

        public void setIsValid(boolean isValid)
        {
            this.isValid = isValid;
        }
    }

    public void update()
    {
        robotStateViz.update(arm.getAngle(), elevator.getHeight());
    }

    // funnelroller
    public class FunnelRoller
    {
        private Distance funnelRollerDistance;

        FunnelRoller()
        {
            funnelRollerDistance = Inches.of(0);
        }

        public void setFunnelRollerDistance(Distance rollerDistance)
        {
            this.funnelRollerDistance = rollerDistance;
        }

        public Distance getFunnelRollerDistance()
        {
            return funnelRollerDistance;
        }
    }

    // EXAMPLES =======================
    public class Examples
    {
        private Angle armAngle;
        private Distance rollerDistance;

        Examples()
        {
            armAngle = Degrees.of(0.0);
            rollerDistance = Inches.of(0.0);
        }

        public void setArmAngle(Angle armAngle)
        {
            this.armAngle = armAngle;
        }

        public Angle getArmAngle()
        {
            return armAngle;
        }

        public void setRollerDistance(Distance rollerDistance)
        {
            this.rollerDistance = rollerDistance;
        }

        public Distance getRollerDistance()
        {
            return rollerDistance;
        }

    }

}
