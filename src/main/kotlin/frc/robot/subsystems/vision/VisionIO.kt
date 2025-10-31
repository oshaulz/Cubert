package frc.robot.subsystems.vision

import edu.wpi.first.math.geometry.Pose3d
import org.littletonrobotics.junction.inputs.LoggableInputs

/**
 * IO interface for vision subsystems. Based on the 6328 AdvantageKit vision template.
 */
interface VisionIO {
    /**
     * Container for vision inputs.
     */
    class VisionIOInputs : LoggableInputs {
        var connected = false
        var timestampSeconds = 0.0
        var tagPoses: Array<Pose3d?> = arrayOfNulls(0)
        var robotPose: Pose3d? = null
        var ambiguity = 0.0
        var tagCount = 0

        override fun toLog(table: org.littletonrobotics.junction.LogTable) {
            table.put("Connected", connected)
            table.put("TimestampSeconds", timestampSeconds)
            table.put("Ambiguity", ambiguity)
            table.put("TagCount", tagCount)

            if (robotPose != null) {
                table.put("RobotPose", robotPose)
            } else {
                table.put("RobotPose", null as Pose3d?)
            }

            // Log tag poses - convert to array and log count
            val tagPosesArray = tagPoses.filterNotNull().toTypedArray()
            table.put("TagPoseCount", tagPosesArray.size)
            for (i in tagPosesArray.indices) {
                table.put("TagPose$i", tagPosesArray[i])
            }
        }

        override fun fromLog(table: org.littletonrobotics.junction.LogTable) {
            connected = table.get("Connected", false)
            timestampSeconds = table.get("TimestampSeconds", 0.0)
            ambiguity = table.get("Ambiguity", 0.0)
            tagCount = table.get("TagCount", 0)
            
            @Suppress("UNCHECKED_CAST")
            val robotPoseValue = try {
                table.get<Pose3d>("RobotPose", null as Pose3d?) as? Pose3d?
            } catch (e: Exception) {
                null
            }
            robotPose = robotPoseValue

            val tagPoseCount = table.get("TagPoseCount", 0)
            val tagPosesArray = arrayOfNulls<Pose3d>(tagPoseCount)
            for (i in 0 until tagPoseCount) {
                @Suppress("UNCHECKED_CAST")
                tagPosesArray[i] = try {
                    table.get<Pose3d>("TagPose$i", null as Pose3d?) as? Pose3d?
                } catch (e: Exception) {
                    null
                }
            }
            tagPoses = tagPosesArray
        }
    }

    /**
     * Updates the inputs with the current vision data.
     */
    fun updateInputs(inputs: VisionIOInputs)
}

