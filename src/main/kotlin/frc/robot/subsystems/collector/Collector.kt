package frc.robot.subsystems.collector

import edu.wpi.first.math.MathUtil
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.littletonrobotics.junction.Logger

import org.littletonrobotics.junction.inputs.LoggableInputs
import org.littletonrobotics.junction.AutoLogOutput

class Collector(private val io: CollectorIO) : SubsystemBase() {
    private val inputs = CollectorIOInputsAutoLogged()

    override fun periodic() {
        io.updateInputs(inputs)
        (inputs as? LoggableInputs)?.let {
            Logger.processInputs("Collector", it)
        }

        if (DriverStation.isDisabled()) {
            stop()
        }
    }

    fun setVoltage(volts: Double) {
        io.setVoltage(MathUtil.clamp(volts, -12.0, 12.0))
    }

    fun collect() {
        setVoltage(CollectorConstants.COLLECT_VOLTAGE)
    }

    fun eject() {
        setVoltage(CollectorConstants.EJECT_VOLTAGE)
    }

    fun stop() {
        setVoltage(0.0)
    }
    
    @AutoLogOutput
    fun hasGamePiece(): Boolean {
        return inputs.objectDetected
    }
}
