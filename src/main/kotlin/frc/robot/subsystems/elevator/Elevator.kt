package frc.robot.subsystems.elevator

import edu.wpi.first.math.MathUtil
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.littletonrobotics.junction.Logger

class Elevator(private val io: ElevatorIO) : SubsystemBase() {
    private val inputs = ElevatorIOInputsAutoLogged()

    companion object {
        const val MAX_HEIGHT_METERS = 1.2192 // 4 Feet
        const val LEVEL_1_METERS = 0.0 // Bottom / Intake
        const val LEVEL_2_METERS = 0.5 // Placeholder
        const val LEVEL_3_METERS = 1.0 // Placeholder
        const val LEVEL_4_METERS = 1.2192 // Clamped to max height
        const val TOLERANCE_METERS = 0.05
    }

    override fun periodic() {
        io.updateInputs(inputs)
        Logger.processInputs("Elevator", inputs)
    }

    fun setPosition(meters: Double) {
        io.setPosition(MathUtil.clamp(meters, 0.0, MAX_HEIGHT_METERS))
    }

    fun setVoltage(volts: Double) {
        io.setVoltage(volts)
    }

    fun getPositionMeters(): Double {
        return inputs.positionMeters
    }

    @org.littletonrobotics.junction.AutoLogOutput
    fun isAtSetpoint(targetMeters: Double): Boolean {
        return Math.abs(inputs.positionMeters - targetMeters) < TOLERANCE_METERS
    }
    
    @org.littletonrobotics.junction.AutoLogOutput
    fun atBottom(): Boolean {
        return isAtSetpoint(LEVEL_1_METERS)
    }
}
