package frc.robot.subsystems.intake

import org.littletonrobotics.junction.AutoLog

@AutoLog
open class IntakeIOInputs {
    @JvmField var pivotPositionRad = 0.0
    @JvmField var pivotVelocityRadPerSec = 0.0
    @JvmField var pivotAppliedVolts = 0.0
    @JvmField var pivotCurrentAmps = 0.0
    @JvmField var pivotTempCelcius = 0.0

    @JvmField var rollerVelocityRadPerSec = 0.0
    @JvmField var rollerAppliedVolts = 0.0
    @JvmField var rollerCurrentAmps = 0.0
    @JvmField var rollerTempCelcius = 0.0
}

interface IntakeIO {
    fun updateInputs(inputs: IntakeIOInputs) {}

    /** Run pivot at voltage */
    fun setPivotVoltage(volts: Double) {}

    /** Run pivot to position (closed loop) */
    fun setPivotPosition(rad: Double) {}

    /** Run roller at voltage */
    fun setRollerVoltage(volts: Double) {}
}
