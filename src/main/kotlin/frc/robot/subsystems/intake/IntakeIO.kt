package frc.robot.subsystems.intake

import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Voltage
import org.littletonrobotics.junction.AutoLog

/**
 * IO interface for the Intake subsystem.
 */
interface IntakeIO {
    @AutoLog
    open class IntakeIOInputs {
        @JvmField var pivotPositionRot = 0.0
        @JvmField var pivotVelocityRps = 0.0
        @JvmField var pivotAppliedVolts = 0.0
        @JvmField var pivotCurrentAmps = 0.0
        @JvmField var pivotTempCelcius = 0.0

        @JvmField var rollerVelocityRps = 0.0
        @JvmField var rollerAppliedVolts = 0.0
        @JvmField var rollerCurrentAmps = 0.0
        @JvmField var rollerTempCelcius = 0.0
    }

    /** Updates the set of loggable inputs. */
    fun updateInputs(inputs: IntakeIOInputs) {}

    /** Run the pivot motor at the specified voltage. */
    fun setPivotVoltage(volts: Voltage) {}

    /** Run the roller motor at the specified voltage. */
    fun setRollerVoltage(volts: Voltage) {}

    /** Run the pivot motor to the specified position. */
    fun setPivotPosition(position: Angle) {}
}
