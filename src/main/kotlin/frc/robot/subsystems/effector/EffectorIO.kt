package frc.robot.subsystems.effector

import org.littletonrobotics.junction.AutoLog

interface EffectorIO {
    @AutoLog
    open class EffectorIOInputs {
        @JvmField var launcherVelocityRps = 0.0
        @JvmField var launcherAppliedVolts = 0.0
        @JvmField var launcherCurrentAmps = 0.0
        @JvmField var launcherTempCelcius = 0.0

        @JvmField var queueVelocityRps = 0.0
        @JvmField var queueAppliedVolts = 0.0
        @JvmField var queueCurrentAmps = 0.0
        @JvmField var queueTempCelcius = 0.0

        @JvmField var entryDistanceMeters = 0.0
        @JvmField var isEntryValid = false
        
        @JvmField var shooterDistanceMeters = 0.0
        @JvmField var isShooterValid = false
    }

    /** Updates the set of loggable inputs. */
    fun updateInputs(inputs: EffectorIOInputs) {}

    /** Run the launcher motor at the specified voltage. */
    fun setLauncherVoltage(volts: Double) {}

    /** Run the queue motor at the specified voltage. */
    fun setQueueVoltage(volts: Double) {}
    
    /** Run the launcher motor at the specified velocity in RPS. */
    fun setLauncherVelocity(velocityRps: Double) {}
}
