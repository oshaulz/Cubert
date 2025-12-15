package frc.robot.subsystems.intake

import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.littletonrobotics.junction.Logger

class Intake(private val io: IntakeIO) : SubsystemBase() {
    private val inputs = IntakeIOInputsAutoLogged()

    companion object {
        val DEPLOY_POSITION_ROT = 0.25 // 90 degrees
        val STOW_POSITION_ROT = 0.0 // 0 degrees
        const val INTAKE_VOLTAGE = 8.0
        const val EJECT_VOLTAGE = -8.0
    }

    override fun periodic() {
        io.updateInputs(inputs)
        Logger.processInputs("Intake", inputs)
    }

    fun setPivotVoltage(volts: Double) {
        io.setPivotVoltage(volts)
    }

    fun setRollerVoltage(volts: Double) {
        io.setRollerVoltage(volts)
    }

    fun setPivotPosition(rotations: Double) {
        io.setPivotPosition(rotations)
    }

    fun getPivotPositionRot(): Double {
        return inputs.pivotPositionRot
    }
}
