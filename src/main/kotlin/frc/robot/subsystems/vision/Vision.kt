package frc.robot.subsystems.vision

import edu.wpi.first.math.Matrix
import edu.wpi.first.math.Nat
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.numbers.N1
import edu.wpi.first.math.numbers.N3
import edu.wpi.first.wpilibj2.command.SubsystemBase
import frc.robot.VisionConstants
import frc.robot.subsystems.drive.Drive
import org.littletonrobotics.junction.AutoLogOutput
import org.littletonrobotics.junction.Logger

/**
 * Vision subsystem that processes vision data and integrates with pose estimation.
 * Based on the 6328 AdvantageKit vision template.
 */
class Vision(
    private val visionIO: VisionIO,
    private val drive: Drive
) : SubsystemBase() {
    private val inputs = VisionIO.VisionIOInputs()

    // Hold only the last rejected pose
    private var _lastRejectedPose: Pose2d? = null

    @get:AutoLogOutput(key = "Vision/TagPoses")
    private val tagPoses: Array<Pose2d?>
        get() = inputs.tagPoses.mapNotNull { it?.toPose2d() }.toTypedArray()

    @get:AutoLogOutput(key = "Vision/EstimatedPose")
    private val estimatedPose: Pose2d?
        get() = inputs.robotPose?.toPose2d()

    override fun periodic() {
        visionIO.updateInputs(inputs)

        if (!inputs.connected || inputs.robotPose == null) {
            return
        }

        val robotPose2d = inputs.robotPose!!.toPose2d()
        val currentRobotPose = drive.pose

        // Check if pose estimate meets quality criteria
        if (inputs.ambiguity < VisionConstants.minAmbiguity) {
            _lastRejectedPose = robotPose2d
            return
        }

        // Check if pose change is too large (likely incorrect)
        if (currentRobotPose != null) {
            val poseDifference = robotPose2d.relativeTo(currentRobotPose)
            val distance = poseDifference.translation.norm
            val angle = poseDifference.rotation.radians

            if (distance > VisionConstants.maxPoseDifferenceMeters ||
                angle > VisionConstants.maxPoseDifferenceRadians
            ) {
                _lastRejectedPose = robotPose2d
                return
            }
        }

        // Calculate standard deviations based on ambiguity and tag count
        val stdDevs = calculateStdDevs(inputs.ambiguity, inputs.tagCount)

        // Add vision measurement to pose estimator
        drive.addVisionMeasurement(robotPose2d, inputs.timestampSeconds, stdDevs)

        Logger.recordOutput("Vision/Accepted", true)
    }

    /**
     * Calculates standard deviations for vision measurements based on ambiguity and tag count.
     * Lower ambiguity and more tags result in lower standard deviations (more trust).
     */
    private fun calculateStdDevs(ambiguity: Double, tagCount: Int): Matrix<N3?, N1?> {
        val baseStdDevs = VisionConstants.maxVisionStdDevs.copyOf()

        // Reduce standard deviations based on ambiguity (lower ambiguity = more trust)
        val ambiguityMultiplier = 1.0 - (1.0 - ambiguity) * 0.5
        for (i in baseStdDevs.indices) {
            baseStdDevs[i] *= ambiguityMultiplier
        }

        // Reduce standard deviations based on tag count (more tags = more trust)
        val tagCountMultiplier = when {
            tagCount >= 3 -> 0.5 // Multiple tags provide high confidence
            tagCount == 2 -> 0.7 // Two tags provide medium confidence
            else -> 1.0 // Single tag provides lower confidence
        }

        for (i in baseStdDevs.indices) {
            baseStdDevs[i] *= tagCountMultiplier
        }

        return Matrix(Nat.N3(), Nat.N1(), baseStdDevs)
    }
}

