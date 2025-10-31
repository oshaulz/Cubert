package frc.robot.subsystems.vision

import edu.wpi.first.apriltag.AprilTagFieldLayout
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Pose3d
import edu.wpi.first.math.geometry.Transform3d
import frc.robot.VisionConstants
import org.littletonrobotics.junction.Logger
import org.photonvision.PhotonCamera
import org.photonvision.PhotonPoseEstimator
import org.photonvision.simulation.PhotonCameraSim
import org.photonvision.simulation.SimCameraProperties
import org.photonvision.simulation.VisionSystemSim
import org.photonvision.targeting.PhotonPipelineResult

/**
 * PhotonVision simulation implementation of VisionIO.
 * Uses VisionSystemSim to simulate camera vision on the field.
 * See: https://docs.photonvision.org/en/latest/docs/simulation/simulation-java.html
 */
class VisionIOSim(
    private val cameraName: String,
    private val robotPoseSupplier: () -> Pose2d?
) : VisionIO {
    private val camera = PhotonCamera(cameraName)
    // Create vision system simulation with a unique label
    private val visionSim: VisionSystemSim = VisionSystemSim("main")
    private val cameraSim: PhotonCameraSim
    private val poseEstimator: PhotonPoseEstimator

    init {

        // Configure simulated camera properties for Luma P1
        // See: https://luma.vision/products/p1
        // Specifications:
        // - OV9281 global shutter camera
        // - Up to 1280x800 at 120fps capture
        // - 80° horizontal FOV, 56° vertical FOV
        val cameraProps = SimCameraProperties()
        // Use 1280x800 resolution (max resolution for Luma P1)
        cameraProps.setCalibration(1280, 800, edu.wpi.first.math.geometry.Rotation2d.fromDegrees(80.0))
        cameraProps.setCalibError(0.25, 0.08) // Approximate detection noise
        // Luma P1 can capture at up to 120fps, but we'll use a reasonable framerate for vision processing
        cameraProps.setFPS(30.0) // Camera framerate (lower than max for consistent processing)
        // Global shutter cameras typically have lower latency than rolling shutter
        cameraProps.setAvgLatencyMs(25.0) // Average latency (lower due to global shutter)
        cameraProps.setLatencyStdDevMs(3.0) // Latency standard deviation (more consistent with global shutter)

        // Create simulated camera
        cameraSim = PhotonCameraSim(camera, cameraProps)

        // Add AprilTag field layout to simulation
        visionSim.addAprilTags(VisionConstants.aprilTagFieldLayout)

        // Initialize PhotonPoseEstimator for pose estimation
        poseEstimator = PhotonPoseEstimator(
            VisionConstants.aprilTagFieldLayout,
            VisionConstants.poseStrategy,
            VisionConstants.robotToCamera
        )
        poseEstimator.setMultiTagFallbackStrategy(
            PhotonPoseEstimator.PoseStrategy.LOWEST_AMBIGUITY
        )

        // Add camera to vision system with robot-to-camera transform
        visionSim.addCamera(cameraSim, VisionConstants.robotToCamera)

        // Enable camera streams for visualization
        // Raw stream: http://localhost:1181/stream.mjpg
        // Processed stream: http://localhost:1182/stream.mjpg
        // Also available in Shuffleboard's CameraServer tab
        cameraSim.enableRawStream(true)
        cameraSim.enableProcessedStream(true)
        // Optional: Enable wireframe overlay (may increase loop time)
        // cameraSim.enableDrawWireframe(true)
    }

    /**
     * Updates the vision simulation with the current robot pose.
     * This should be called periodically in simulationPeriodic().
     */
    fun update(robotPose: Pose2d) {
        visionSim.update(robotPose)
    }

    override fun updateInputs(inputs: VisionIO.VisionIOInputs) {
        // Update vision simulation with current robot pose
        robotPoseSupplier()?.let { pose ->
            visionSim.update(pose)
        }

        inputs.connected = camera.isConnected

        if (!inputs.connected) {
            inputs.timestampSeconds = 0.0
            inputs.tagPoses = arrayOfNulls(0)
            inputs.robotPose = null
            inputs.ambiguity = 1.0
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
            var minAmbiguity = 1.0

            for (target in targets) {
                val fiducialId = target.fiducialId
                if (fiducialId >= 0) {
                    val tagPoseOptional = VisionConstants.aprilTagFieldLayout.getTagPose(fiducialId)
                    if (tagPoseOptional.isPresent) {
                        tagPosesList.add(tagPoseOptional.get())
                    }
                    val targetAmbiguity = target.poseAmbiguity
                    if (targetAmbiguity >= 0 && targetAmbiguity < minAmbiguity) {
                        minAmbiguity = targetAmbiguity
                    }
                }
            }
            inputs.tagPoses = tagPosesList.toTypedArray()

            // Try to get multi-tag result first (calculated in simulation)
            val multiTagResult = result.multiTagResult
            if (multiTagResult.isPresent) {
                // Multi-tag pose available
                val multiTag = multiTagResult.get()
                val fieldToCamera = multiTag.estimatedPose.best

                // Convert field-to-camera transform to robot pose
                val fieldOrigin = Pose3d()
                val cameraPoseInField = fieldOrigin.transformBy(fieldToCamera)
                val robotPose3d = cameraPoseInField.transformBy(VisionConstants.robotToCamera.inverse())
                inputs.robotPose = robotPose3d

                // Multi-tag poses have low ambiguity
                inputs.ambiguity = if (inputs.tagCount >= 2) {
                    minAmbiguity * 0.2
                } else {
                    minAmbiguity
                }
            } else {
                // Fall back to PhotonPoseEstimator
                val estimatedPoseOptional = poseEstimator.update(result)
                if (estimatedPoseOptional.isPresent) {
                    val estimatedPose = estimatedPoseOptional.get()
                    inputs.robotPose = estimatedPose.estimatedPose
                    inputs.ambiguity = minAmbiguity
                } else {
                    inputs.robotPose = null
                    inputs.ambiguity = 1.0
                }
            }
        } else {
            // No targets detected - preserve previous tag poses to prevent flickering
            // Only update timestamp and set high ambiguity
            // Don't clear tagPoses or robotPose - keep previous values
            inputs.ambiguity = 1.0
            inputs.tagCount = 0
        }

        Logger.processInputs("Vision/$cameraName", inputs)
    }

    /**
     * Gets the debug field for visualization.
     * This can be added to Shuffleboard or AdvantageScope.
     */
    fun getDebugField() = visionSim.debugField
}

