package frc.robot.subsystems.singulator

import edu.wpi.first.units.measure.Voltage
import org.littletonrobotics.junction.AutoLog

/**
 * IO interface for the Singulator subsystem.
 */
interface SingulatorIO {
    @AutoLog
    open class SingulatorIOInputs {
        @JvmField var rollerVelocityRps = 0.0
        @JvmField var rollerAppliedVolts = 0.0
        @JvmField var rollerCurrentAmps = 0.0
        @JvmField var rollerTempCelcius = 0.0

        @JvmField var distanceMeters = 0.0
        @JvmField var isRangeValid = false
    }

    /** Updates the set of loggable inputs. */
    fun updateInputs(inputs: SingulatorIOInputs) {}

    /** Run the roller motor at the specified voltage. */
    fun setRollerVoltage(volts: Voltage) {}
}
