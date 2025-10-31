package frc.robot.subsystems.vision

import edu.wpi.first.math.geometry.Pose3d
import frc.robot.VisionConstants
import org.littletonrobotics.junction.Logger
import org.photonvision.PhotonCamera
import org.photonvision.PhotonPoseEstimator
import org.photonvision.common.hardware.VisionLEDMode

/**
 * PhotonVision implementation of VisionIO using multi-tag 3D pose estimation.
 * Based on the 6328 AdvantageKit vision template and PhotonVision documentation.
 * See: https://docs.photonvision.org/en/latest/docs/apriltag-pipelines/index.html
 */
class VisionIOPhotonVision(private val cameraName: String) : VisionIO {
    private val camera = PhotonCamera(cameraName)
    // Initialize PhotonPoseEstimator with multi-tag 3D pose estimation strategy
    // MULTI_TAG_PNP_ON_COPROCESSOR uses multi-tag PnP solving on the coprocessor for best accuracy
    private val poseEstimator: PhotonPoseEstimator = PhotonPoseEstimator(
        VisionConstants.aprilTagFieldLayout,
        VisionConstants.poseStrategy,
        VisionConstants.robotToCamera
    )

    init {

        // Set fallback strategy for when multi-tag estimation fails
        // LOWEST_AMBIGUITY uses the single tag with the lowest ambiguity
        poseEstimator.setMultiTagFallbackStrategy(
            PhotonPoseEstimator.PoseStrategy.LOWEST_AMBIGUITY
        )
    }

    override fun updateInputs(inputs: VisionIO.VisionIOInputs) {
        inputs.connected = camera.isConnected

        if (!inputs.connected) {
            inputs.timestampSeconds = 0.0
            inputs.tagPoses = arrayOfNulls(0)
            inputs.robotPose = null
            inputs.ambiguity = 1.0 // High ambiguity when disconnected
            inputs.tagCount = 0
            return
        }

        // Use getAllUnreadResults() instead of deprecated latestResult
        // This prevents missing results or duplicates
        val unreadResults = camera.getAllUnreadResults()
        
        // Process the most recent result (last in the list)
        // If no results, preserve previous values (don't clear tag poses)
        if (unreadResults.isEmpty()) {
            // Don't update tag poses - keep previous values to prevent flickering
            return
        }
        
        val result = unreadResults.last() // Most recent result
        inputs.timestampSeconds = result.timestampSeconds

        if (result.hasTargets()) {
            val targets = result.targets
            inputs.tagCount = targets.size

            // Extract tag poses from detected AprilTags
            val tagPosesList = mutableListOf<Pose3d?>()
            var minAmbiguity = 1.0 // Track minimum ambiguity from all targets
            
            for (target in targets) {
                val fiducialId = target.fiducialId
                if (fiducialId >= 0) {
                    val tagPoseOptional = VisionConstants.aprilTagFieldLayout.getTagPose(fiducialId)
                    if (tagPoseOptional.isPresent) {
                        tagPosesList.add(tagPoseOptional.get())
                    }
                    // Extract ambiguity from target (lower is better, 0 = no ambiguity)
                    val targetAmbiguity = target.poseAmbiguity
                    if (targetAmbiguity >= 0 && targetAmbiguity < minAmbiguity) {
                        minAmbiguity = targetAmbiguity
                    }
                }
            }
            inputs.tagPoses = tagPosesList.toTypedArray()

            // Try to get multi-tag result first (calculated on coprocessor)
            // See: https://docs.photonvision.org/en/latest/docs/apriltag-pipelines/multitag.html#enabling-multitag
            val multiTagResult = result.multiTagResult
            if (multiTagResult.isPresent) {
                // Multi-tag pose was calculated on the coprocessor
                // This provides the most accurate pose estimate when multiple tags are visible
                val multiTag = multiTagResult.get()
                val fieldToCamera = multiTag.estimatedPose.best
                
                // Convert field-to-camera transform to robot pose
                // fieldToCamera: Transform from field origin to camera coordinate frame
                // robotToCamera: Transform from robot center to camera coordinate frame
                // To get robot pose: start at field origin, apply fieldToCamera to get camera pose,
                // then apply robotToCamera.inverse() to transform from camera frame to robot frame
                val fieldOrigin = Pose3d()
                val cameraPoseInField = fieldOrigin.transformBy(fieldToCamera)
                val robotPose3d = cameraPoseInField.transformBy(VisionConstants.robotToCamera.inverse())
                inputs.robotPose = robotPose3d
                
                // Multi-tag poses have very low ambiguity (close to 0)
                // The ambiguity is already reduced by combining multiple tags
                // Multi-tag estimation significantly reduces pose uncertainty
                inputs.ambiguity = if (inputs.tagCount >= 2) {
                    // Multi-tag: use much lower ambiguity since multiple tags reduce uncertainty
                    // Typically multi-tag ambiguity is < 0.1, so we scale single-tag ambiguity down
                    minAmbiguity * 0.2
                } else {
                    minAmbiguity
                }
            } else {
                // Fall back to PhotonPoseEstimator (uses single-tag or other strategies)
                // This handles cases where multi-tag isn't available or enabled
                val estimatedPoseOptional = poseEstimator.update(result)
                if (estimatedPoseOptional.isPresent) {
                    val estimatedPose = estimatedPoseOptional.get()
                    inputs.robotPose = estimatedPose.estimatedPose
                    inputs.ambiguity = minAmbiguity // Use single-tag ambiguity
                } else {
                    // No valid pose estimate available
                    inputs.robotPose = null
                    inputs.ambiguity = 1.0 // High ambiguity when no pose found
                }
            }
        } else {
            // No targets detected - preserve previous tag poses to prevent flickering
            // Only update timestamp and set high ambiguity
            // Don't clear tagPoses or robotPose - keep previous values
            inputs.ambiguity = 1.0 // High ambiguity when no targets
            inputs.tagCount = 0
        }

        Logger.processInputs("Vision/$cameraName", inputs)
    }

    /**
     * Sets the LED mode for the camera.
     */
    fun setLEDMode(mode: VisionLEDMode) {
        camera.setLED(mode)
    }

    /**
     * Gets the current LED mode.
     */
    fun getLEDMode(): VisionLEDMode {
        return camera.ledMode
    }
}

