package frc.robot.subsystems.collector

import org.littletonrobotics.junction.AutoLog

@AutoLog
open class CollectorIOInputs {
    @JvmField var velocityRadPerSec = 0.0
    @JvmField var appliedVolts = 0.0
    @JvmField var currentAmps = 0.0
    @JvmField var tempCelcius = 0.0
    @JvmField var objectDetected = false
}

interface CollectorIO {
    fun updateInputs(inputs: CollectorIOInputs) {}

    fun setVoltage(volts: Double) {}
}
