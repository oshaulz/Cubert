package frc.robot.subsystems.elevator

import org.littletonrobotics.junction.AutoLog

interface ElevatorIO {
    @AutoLog
    open class ElevatorIOInputs {
        @JvmField var positionMeters = 0.0
        @JvmField var velocityMetersPerSec = 0.0
        @JvmField var leaderAppliedVolts = 0.0
        @JvmField var leaderCurrentAmps = 0.0
        @JvmField var leaderTempCelcius = 0.0
        
        @JvmField var followerAppliedVolts = 0.0
        @JvmField var followerCurrentAmps = 0.0
        @JvmField var followerTempCelcius = 0.0
    }

    /** Updates the set of loggable inputs. */
    fun updateInputs(inputs: ElevatorIOInputs) {}

    /** Run the elevator to the specified position in meters using closed-loop control. */
    fun setPosition(meters: Double) {}

    /** Run the elevator at the specified voltage. */
    fun setVoltage(volts: Double) {}
}
