package frc.robot

import edu.wpi.first.apriltag.AprilTagFieldLayout
import edu.wpi.first.apriltag.AprilTagFields
import edu.wpi.first.math.geometry.Pose3d
import edu.wpi.first.math.geometry.Rotation3d
import edu.wpi.first.math.geometry.Transform3d
import edu.wpi.first.math.util.Units
import org.photonvision.PhotonPoseEstimator.PoseStrategy

/**
 * Constants for vision processing. Based on the 6328 AdvantageKit vision template.
 */
object VisionConstants {
    // Robot to camera transform (pose of camera relative to robot center)
    // TODO: Update these values to match your camera mounting position
    val robotToCamera =
        Transform3d(
            Units.inchesToMeters(0.0), // Forward (positive X)
            Units.inchesToMeters(0.0), // Left (positive Y)
            Units.inchesToMeters(0.0), // Up (positive Z)
            Rotation3d(0.0, 0.0, 0.0) // Roll, Pitch, Yaw
        )

    // AprilTag field layout - loads from WPILib's standard layouts
    // Note: Update this to match your FRC year's field layout (e.g., k2025Crescendo for 2025)
    @Suppress("DEPRECATION")
    val aprilTagFieldLayout: AprilTagFieldLayout = AprilTagFields.kDefaultField.loadAprilTagLayoutField()

    // Vision processing configuration
    // MULTI_TAG_PNP_ON_COPROCESSOR: Uses multi-tag PnP solving on coprocessor for best accuracy
    // This leverages PhotonVision's multi-tag 3D pose estimation capabilities
    // See: https://docs.photonvision.org/en/latest/docs/apriltag-pipelines/multitag.html
    val poseStrategy = PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR

    // Vision measurement filtering
    val maxVisionStdDevs = doubleArrayOf(0.9, 0.9, 0.9) // X, Y, Theta standard deviations
    val minAmbiguity = 0.2 // Minimum tag ambiguity to accept pose estimate
    val maxPoseDifferenceMeters = 0.5 // Maximum change in pose per update (meters)
    val maxPoseDifferenceRadians = Units.degreesToRadians(30.0) // Maximum change in rotation per update
}

