package frc.robot.subsystems.shooter

import org.littletonrobotics.junction.AutoLog

@AutoLog
open class ShooterIOInputs {
    @JvmField var velocityRadPerSec = 0.0
    @JvmField var appliedVolts = 0.0
    @JvmField var currentAmps = 0.0
    @JvmField var tempCelcius = 0.0
}

interface ShooterIO {
    fun updateInputs(inputs: ShooterIOInputs) {}

    fun setVoltage(volts: Double) {}

    fun setVelocity(radPerSec: Double) {}
}
