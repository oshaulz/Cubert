package frc.robot.subsystems.elevator

import edu.wpi.first.units.measure.Distance
import edu.wpi.first.units.measure.Voltage
import org.littletonrobotics.junction.AutoLog

/**
 * IO interface for the Elevator subsystem.
 */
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

    /** Run the elevator to the specified position using closed-loop control. */
    fun setPosition(position: Distance) {}

    /** Run the elevator at the specified voltage. */
    fun setVoltage(volts: Voltage) {}
}
