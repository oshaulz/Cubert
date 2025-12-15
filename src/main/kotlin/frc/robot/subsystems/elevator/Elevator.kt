package frc.robot.subsystems.elevator

import edu.wpi.first.math.MathUtil
import edu.wpi.first.units.Units.Meters
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.units.measure.Voltage
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.littletonrobotics.junction.Logger
import kotlin.math.abs

/**
 * The Elevator subsystem controls the vertical lift mechanism.
 */
class Elevator(private val io: ElevatorIO) : SubsystemBase() {
    private val inputs = ElevatorIOInputsAutoLogged()

    companion object {
        val MAX_HEIGHT = Meters.of(1.2192) // 4 Feet
        val LEVEL_1 = Meters.of(0.0) // Bottom / Intake
        val LEVEL_2 = Meters.of(0.5) // Placeholder
        val LEVEL_3 = Meters.of(1.0) // Placeholder
        val LEVEL_4 = Meters.of(1.2192) // Clamped to max height
        val TOLERANCE = Meters.of(0.05)
    }

    override fun periodic() {
        io.updateInputs(inputs)
        Logger.processInputs("Elevator", inputs)
    }

    /** Sets the elevator position. */
    fun setPosition(position: Distance) {
        // Clamp position to valid range
        val clamped = MathUtil.clamp(position.`in`(Meters), 0.0, MAX_HEIGHT.`in`(Meters))
        io.setPosition(Meters.of(clamped))
    }

    /** Sets the elevator voltage. */
    fun setVoltage(volts: Voltage) {
        io.setVoltage(volts)
    }

    /** Returns the current position in meters. */
    fun getPositionMeters(): Double {
        return inputs.positionMeters
    }

    @org.littletonrobotics.junction.AutoLogOutput
    fun isAtSetpoint(target: Distance): Boolean {
        return abs(inputs.positionMeters - target.`in`(Meters)) < TOLERANCE.`in`(Meters)
    }
    
    @org.littletonrobotics.junction.AutoLogOutput
    fun atBottom(): Boolean {
        return isAtSetpoint(LEVEL_1)
    }
}
