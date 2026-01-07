// Copyright (c) 2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.utils;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;

// import org.littletonrobotics.vehicletrajectoryservice.VehicleTrajectoryServiceOuterClass.ModuleForce;
// import org.littletonrobotics.vehicletrajectoryservice.VehicleTrajectoryServiceOuterClass.VehicleState;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.measure.Distance;
import frc.lib.util.FieldUtil;
import frc.robot.configuration.Constants;

public class FieldUtil_2025
{

    public static Pose2d robotPoseFromBranchpose(Pose2d branchPose)
    {

        Rotation2d rotation = branchPose.getRotation();
        // Move the point half the robot length + 5 inches in the same direction as the branch
        Translation2d translation = new Translation2d(Constants.SWERVE.ROBOT_AND_BUMPERS_LENGTH.times(0.5)
                .plus(Constants.FIELD.DISTANCE_FROM_BRANCH_IN),
                Inches.of(0));
        Translation2d newPoseTranslation = branchPose.getTranslation().plus(translation.rotateBy(rotation));

        // Put the translation and the pose together, flip to robot to point at the reef
        Pose2d finalPose = new Pose2d(FieldUtil.apply(newPoseTranslation), rotation.rotateBy(new Rotation2d(Degrees.of(180))));
        return finalPose;
    }

    public static Pose2d robotPoseFromFacePose(Pose2d facePose, Distance distanceAway)
    {

        Rotation2d rotation = facePose.getRotation();
        // Move the point half the robot length + 5 inches in the same direction as the branch
        Translation2d translation = new Translation2d(Constants.SWERVE.ROBOT_AND_BUMPERS_LENGTH.times(0.5)
                .plus(distanceAway),
                Inches.of(0));
        Translation2d newPoseTranslation = facePose.getTranslation().plus(translation.rotateBy(rotation));

        // Put the translation and the pose together, flip to robot to point at the reef
        Pose2d finalPose = new Pose2d(FieldUtil.apply(newPoseTranslation), rotation.rotateBy(new Rotation2d(Degrees.of(180))));
        return finalPose;
    }

    public static Pose2d getBranch2dPose(String branch)
    {
        if (FieldConstants_2025.Reef.getBranchPose(branch).isEmpty())
        {
            return new Pose2d();
        }
        return FieldConstants_2025.Reef.getBranchPose(branch).get(FieldConstants_2025.ReefHeight.L4).toPose2d();
    }

    public static Pose2d getFaceCenter(String face)
    {
        return FieldConstants_2025.Reef.centerFaces[FieldConstants_2025.Reef.faceNamesList.indexOf(face)];
    }

    public static Pose2d robotPoseFromBranchName(String branch)
    {
        return robotPoseFromBranchpose(getBranch2dPose(branch));
    }

    public static String getClosestBranch(Pose2d currentPose)
    {
        String finalBranchName = "None";
        double finalDistance = Double.MAX_VALUE;
        for (int i = 1; i < FieldConstants_2025.Reef.branchNamesList.size() - 1; i++)
        {
            String branchName = FieldConstants_2025.Reef.branchNamesList.get(i);
            double distance = FieldUtil.getDistanceToPoint(currentPose, FieldUtil.apply(getBranch2dPose(branchName)));
            if (distance < finalDistance)
            {
                finalBranchName = branchName;
                finalDistance = distance;
            }
        }
        return finalBranchName;
    }

}
