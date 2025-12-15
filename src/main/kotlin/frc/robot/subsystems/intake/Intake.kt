package frc.robot.subsystems.intake

import edu.wpi.first.units.Units.Meters
import edu.wpi.first.units.Units.Rotations
import edu.wpi.first.units.Units.Volts
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Voltage
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.littletonrobotics.junction.Logger

/**
 * The Intake subsystem controls the intake mechanism, including the pivot and roller.
 */
class Intake(private val io: IntakeIO) : SubsystemBase() {
    private val inputs = IntakeIOInputsAutoLogged()

    companion object {
        val DEPLOY_POSITION = Rotations.of(0.25) // 90 degrees
        val STOW_POSITION = Rotations.of(0.0) // 0 degrees
        val INTAKE_VOLTAGE = Volts.of(8.0)
        val EJECT_VOLTAGE = Volts.of(-8.0)
    }

    override fun periodic() {
        io.updateInputs(inputs)
        Logger.processInputs("Intake", inputs)
    }

    /** Sets the pivot voltage. */
    fun setPivotVoltage(volts: Voltage) {
        io.setPivotVoltage(volts)
    }

    /** Sets the roller voltage. */
    fun setRollerVoltage(volts: Voltage) {
        io.setRollerVoltage(volts)
    }

    /** Sets the pivot position. */
    fun setPivotPosition(position: Angle) {
        io.setPivotPosition(position)
    }

    /** Returns the current pivot position in rotations. */
    fun getPivotPositionRot(): Double {
        return inputs.pivotPositionRot
    }
}
