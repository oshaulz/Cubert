package frc.robot.subsystems.intake

import org.littletonrobotics.junction.AutoLog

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
    fun setPivotVoltage(volts: Double) {}

    /** Run the roller motor at the specified voltage. */
    fun setRollerVoltage(volts: Double) {}

    /** Run the pivot motor to the specified position in rotations. */
    fun setPivotPosition(rotations: Double) {}
}
