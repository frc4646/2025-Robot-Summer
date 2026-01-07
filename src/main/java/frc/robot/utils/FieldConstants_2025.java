// Copyright (c) 2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.utils;

import static edu.wpi.first.units.Units.Inches;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Distance;
import frc.lib.util.FieldUtil;

/**
 * Contains various field dimensions and useful reference points. All units are in meters and poses
 * have a blue alliance origin.
 */
public class FieldConstants_2025
{
    public static final double fieldLength = Units.inchesToMeters(690.876);
    public static final double fieldWidth = Units.inchesToMeters(317);
    public static final double startingLineX = Units.inchesToMeters(299.438); // Measured from the inside of starting line

    public static Pose2d[] FieldBoundary =
    {
            new Pose2d(1.75 + 0.25, 0.0 + 0.25, new Rotation2d()),
            new Pose2d(0 + 0.25, 1.25 + 0.25, new Rotation2d()),
            new Pose2d(0 + 0.25, 6.85 - 0.25, new Rotation2d()),
            new Pose2d(1.75 + 0.25, 8.0 - 0.25, new Rotation2d()),
            new Pose2d(fieldLength - 1.75 - 0.25, 8.0 - 0.25, new Rotation2d()),
            new Pose2d(fieldLength - 0 - 0.25, 6.85 - 0.25, new Rotation2d()),
            new Pose2d(fieldLength - 0 - 0.25, 1.25 + 0.25, new Rotation2d()),
            new Pose2d(fieldLength - 1.75 - 0.25, 0.0 + 0.25, new Rotation2d())
    };

    public static class Processor
    {
        public static final Pose2d centerFace = new Pose2d(Units.inchesToMeters(235.726), 0, Rotation2d.fromDegrees(90));
    }

    public static class Barge
    {
        public static final Translation2d farCage = new Translation2d(Units.inchesToMeters(345.428), Units.inchesToMeters(286.779));
        public static final Translation2d middleCage = new Translation2d(Units.inchesToMeters(345.428), Units.inchesToMeters(242.855));
        public static final Translation2d closeCage = new Translation2d(Units.inchesToMeters(345.428), Units.inchesToMeters(199.947));

        // Measured from floor to bottom of cage
        public static final double deepHeight = Units.inchesToMeters(3.125);
        public static final double shallowHeight = Units.inchesToMeters(30.125);
    }

    public static class CoralStation
    {
        public static final Pose2d leftCenterFace = new Pose2d(
                Units.inchesToMeters(33.526),
                Units.inchesToMeters(291.176),
                Rotation2d.fromDegrees(90 - 144.011));
        public static final Pose2d rightCenterFace = new Pose2d(
                Units.inchesToMeters(33.526),
                Units.inchesToMeters(25.824),
                Rotation2d.fromDegrees(144.011 - 90));
    }

    public static class Reef
    {
        public static final Translation2d center = new Translation2d(Units.inchesToMeters(176.746), Units.inchesToMeters(158.501));
        public static final double faceToZoneLine = Units.inchesToMeters(12); // Side of the reef to the inside of the reef zone line

        public static final Pose2d[] centerFaces = new Pose2d[6]; // Starting facing the driver station in clockwise order
        public static final List<Map<ReefHeight, Pose3d>> branchPositions = new ArrayList<>(); // Starting at the right branch facing the driver station in
                                                                                               // clockwise
        public static final Distance faceWidth = Inches.of(37);

        static
        {
            branchPositions.add(0, new HashMap<>());

            // Initialize faces
            centerFaces[0] = new Pose2d(
                    Units.inchesToMeters(144.003),
                    Units.inchesToMeters(158.500),
                    Rotation2d.fromDegrees(180));
            centerFaces[1] = new Pose2d(
                    Units.inchesToMeters(160.373),
                    Units.inchesToMeters(186.857),
                    Rotation2d.fromDegrees(120));
            centerFaces[2] = new Pose2d(
                    Units.inchesToMeters(193.116),
                    Units.inchesToMeters(186.858),
                    Rotation2d.fromDegrees(60));
            centerFaces[3] = new Pose2d(
                    Units.inchesToMeters(209.489),
                    Units.inchesToMeters(158.502),
                    Rotation2d.fromDegrees(0));
            centerFaces[4] = new Pose2d(
                    Units.inchesToMeters(193.118),
                    Units.inchesToMeters(130.145),
                    Rotation2d.fromDegrees(-60));
            centerFaces[5] = new Pose2d(
                    Units.inchesToMeters(160.375),
                    Units.inchesToMeters(130.144),
                    Rotation2d.fromDegrees(-120));

            // Initialize branch positions
            for (int face = 0; face < 6; face++)
            {
                Map<ReefHeight, Pose3d> fillRight = new HashMap<>();
                Map<ReefHeight, Pose3d> fillLeft = new HashMap<>();
                for (var level : ReefHeight.values())
                {
                    Pose2d poseDirection = new Pose2d(center, Rotation2d.fromDegrees(180 - (60 * face)));
                    double adjustX = Units.inchesToMeters(30.738);
                    double adjustY = Units.inchesToMeters(6.469);

                    fillRight.put(
                            level,
                            new Pose3d(
                                    new Translation3d(
                                            poseDirection
                                                    .transformBy(new Transform2d(adjustX, adjustY, new Rotation2d()))
                                                    .getX(),
                                            poseDirection
                                                    .transformBy(new Transform2d(adjustX, adjustY, new Rotation2d()))
                                                    .getY(),
                                            level.height),
                                    new Rotation3d(
                                            0,
                                            Units.degreesToRadians(level.pitch),
                                            poseDirection.getRotation().getRadians())));
                    fillLeft.put(
                            level,
                            new Pose3d(
                                    new Translation3d(
                                            poseDirection
                                                    .transformBy(new Transform2d(adjustX, -adjustY, new Rotation2d()))
                                                    .getX(),
                                            poseDirection
                                                    .transformBy(new Transform2d(adjustX, -adjustY, new Rotation2d()))
                                                    .getY(),
                                            level.height),
                                    new Rotation3d(
                                            0,
                                            Units.degreesToRadians(level.pitch),
                                            poseDirection.getRotation().getRadians())));
                }
                branchPositions.add((face * 2) + 1, fillRight);
                branchPositions.add((face * 2) + 2, fillLeft);
            }
        }
        private static final String[] branchNames =
        {
                "FILLER", "B", "A", "L", "K", "J", "I", "H", "G", "F", "E", "D", "C"
        }; // TODO: this order might be wrong depending on your alliance

        public static final List<String> branchNamesList = Arrays.asList(branchNames);

        private static final String[] faceNames =
        {
                "AB", "KL", "IJ", "GH", "EF", "CD"
        }; // TODO: this order might be wrong depending on your alliance

        public static final List<String> faceNamesList = Arrays.asList(faceNames);

        public static Map<ReefHeight, Pose3d> getBranchPose(String branch)
        {
            int index = branchNamesList.indexOf(branch);
            if (index == -1)
            {
                return new HashMap<ReefHeight, Pose3d>();
            }
            return Reef.branchPositions.get(index);
        }

        public static class BranchPair
        {
            public String leftBranch;
            public String rightBranch;

            BranchPair(String left, String right)
            {
                leftBranch = left;
                rightBranch = right;
            }
        }

        public static Map<String, BranchPair> BranchMap = new HashMap<>();

        static
        {
            BranchMap.put("AB", new BranchPair("A", "B"));
            BranchMap.put("CD", new BranchPair("C", "D"));
            BranchMap.put("EF", new BranchPair("F", "E"));
            BranchMap.put("GH", new BranchPair("H", "G"));
            BranchMap.put("IJ", new BranchPair("J", "I"));
            BranchMap.put("KL", new BranchPair("K", "L"));
        }
    }

    public static class StagingPositions
    {
        // Measured from the center of the ice cream
        public static final Pose2d leftIceCream = new Pose2d(Units.inchesToMeters(48), Units.inchesToMeters(230.5), new Rotation2d());
        public static final Pose2d middleIceCream = new Pose2d(Units.inchesToMeters(48), Units.inchesToMeters(158.5), new Rotation2d());
        public static final Pose2d rightIceCream = new Pose2d(Units.inchesToMeters(48), Units.inchesToMeters(86.5), new Rotation2d());
    }

    public enum ReefHeight
    {
        L4(Units.inchesToMeters(72), -90),
        L3(Units.inchesToMeters(47.625), -35),
        L2(Units.inchesToMeters(31.875), -35),
        L1(Units.inchesToMeters(18), 0);

        ReefHeight(double height, double pitch)
        {
            this.height = height;
            this.pitch = pitch; // in degrees
        }

        public final double height;
        public final double pitch;
    }

    public static class CoralStationZones
    {
        public static List<Pose2d> topCoralStationPoints = Arrays.asList(

                new Pose2d(1.761, 8.0, new Rotation2d()),
                new Pose2d(0, 6.775, new Rotation2d()),
                new Pose2d(0, 5.536, new Rotation2d()),
                new Pose2d(3.0, 8.0, new Rotation2d()));

        public static List<Pose2d> bottomCoralStation = Arrays.asList(

                new Pose2d(1.701, 0.0, new Rotation2d()),
                new Pose2d(0.0, 1.231, new Rotation2d()),
                new Pose2d(0.0, 2.544, new Rotation2d()),
                new Pose2d(3.455, 0.0, new Rotation2d()));

        // 1.761, 8.0
        // 0, 6.775
        // 0, 5.536
        // 3.0, 8.0

        // 0, 1.231
        // 1.701, 0.0
        // 3.455, 0.0
        // 0, 2.544

    }

    public static class ReefZones
    {
        public static Map<String, List<Pose2d>> ReefZoneMap = new HashMap<>();

        private static Pose2d transformToCenter(Pose2d faceEdge)
        {
            return faceEdge.transformBy(faceEdge.minus(new Pose2d(Reef.center, new Rotation2d())).inverse().times(-5));
        }

        public static void updateReefZoneMap()
        {

            for (int face = 0; face < 6; face++)
            {
                Pose2d centerFace = Reef.centerFaces[face];
                // TODO: the outer points just extend 2x the distance from the center to the corner, should probably be configurable.
                Pose2d faceLeft = centerFace
                        .transformBy(new Transform2d(
                                new Translation2d(Inches.of(0), Reef.faceWidth.div(-2.0)),
                                centerFace.getRotation()));
                Pose2d faceRight = centerFace
                        .transformBy(new Transform2d(
                                new Translation2d(Inches.of(0), Reef.faceWidth.div(2.0)),
                                centerFace.getRotation()));
                ReefZoneMap.put(Reef.branchNames[2 + 2 * face] + Reef.branchNames[1 + 2 * face],
                        Arrays.asList(
                                FieldUtil.apply(faceLeft),
                                FieldUtil.apply(faceRight),
                                FieldUtil.apply(transformToCenter(faceRight)),
                                FieldUtil.apply(transformToCenter(faceLeft))

                        ));
            }
        }
    }

    public enum ReefFacePosition
    {
        CENTER,
        RIGHT,
        LEFT
    }
}
