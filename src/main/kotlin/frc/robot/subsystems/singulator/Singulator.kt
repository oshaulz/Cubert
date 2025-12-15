package frc.robot.subsystems.singulator

import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.littletonrobotics.junction.Logger

class Singulator(private val io: SingulatorIO) : SubsystemBase() {
    private val inputs = SingulatorIOInputsAutoLogged()

    companion object {
        const val CUBE_DETECT_THRESHOLD_METERS = 0.2
        const val INTAKE_VOLTAGE = 6.0
        const val FEED_VOLTAGE = 8.0
        const val EJECT_VOLTAGE = -6.0
    }

    override fun periodic() {
        io.updateInputs(inputs)
        Logger.processInputs("Singulator", inputs)
    }

    fun setRollerVoltage(volts: Double) {
        io.setRollerVoltage(volts)
    }

    @org.littletonrobotics.junction.AutoLogOutput
    fun hasCube(): Boolean {
        return inputs.isRangeValid && inputs.distanceMeters < CUBE_DETECT_THRESHOLD_METERS
    }

    fun getDistance(): Double {
        return inputs.distanceMeters
    }
}
