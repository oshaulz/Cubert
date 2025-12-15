package frc.robot.subsystems.singulator

import edu.wpi.first.units.Units.Meters
import edu.wpi.first.units.Units.Volts
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.littletonrobotics.junction.Logger

/**
 * The Singulator subsystem manages the sorting and separation of game pieces.
 */
class Singulator(private val io: SingulatorIO) : SubsystemBase() {
    private val inputs = SingulatorIOInputsAutoLogged()

    companion object {
        val CUBE_DETECT_THRESHOLD = Meters.of(0.2)
        val INTAKE_VOLTAGE = Volts.of(6.0)
        val FEED_VOLTAGE = Volts.of(8.0)
        val EJECT_VOLTAGE = Volts.of(-6.0)
    }

    override fun periodic() {
        io.updateInputs(inputs)
        Logger.processInputs("Singulator", inputs)
    }

    /** Sets the roller voltage. */
    fun setRollerVoltage(volts: edu.wpi.first.units.measure.Voltage) {
        io.setRollerVoltage(volts)
    }

    @org.littletonrobotics.junction.AutoLogOutput
    fun hasCube(): Boolean {
        return inputs.isRangeValid && inputs.distanceMeters < CUBE_DETECT_THRESHOLD.`in`(Meters)
    }

    fun getDistance(): Double {
        return inputs.distanceMeters
    }
}
