package frc.robot.subsystems.elevator

import org.littletonrobotics.junction.AutoLog

interface ElevatorIO {
    @AutoLog
    class ElevatorIOInputs {
        @JvmField
        var motorConnected: Boolean = false
        @JvmField
        var positionMeters: Double = 0.0
        @JvmField
        var velocityMetersPerSec: Double = 0.0
        @JvmField
        var appliedVolts: Double = 0.0
        @JvmField
        var currentAmps: Double = 0.0
        @JvmField
        var atTopLimit: Boolean = false
        @JvmField
        var atBottomLimit: Boolean = false
        
        // Hardware limit switches (if connected)
        @JvmField
        var topLimitSwitch: Boolean = false
        @JvmField
        var bottomLimitSwitch: Boolean = false
    }

    /** Updates the set of loggable inputs. */
    fun updateInputs(inputs: ElevatorIOInputs?) {}

    /** Run the elevator motor at the specified voltage. */
    fun setVoltage(volts: Double) {}

    /** Run the elevator motor at the specified velocity in meters per second. */
    fun setVelocity(velocityMetersPerSec: Double) {}

    /** Run the elevator motor to the specified position in meters. */
    fun setPosition(positionMeters: Double) {}
}

