package frc.robot.subsystems.shooter

import edu.wpi.first.math.MathUtil
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.littletonrobotics.junction.Logger

import org.littletonrobotics.junction.inputs.LoggableInputs
import edu.wpi.first.units.Units
import org.littletonrobotics.junction.AutoLogOutput

class Shooter(private val io: ShooterIO) : SubsystemBase() {
    private val inputs = ShooterIOInputsAutoLogged()

    override fun periodic() {
        io.updateInputs(inputs)
        (inputs as? LoggableInputs)?.let {
            Logger.processInputs("Shooter", it)
        }

        if (DriverStation.isDisabled()) {
            stop()
        }
    }

    fun setVoltage(volts: Double) {
        io.setVoltage(MathUtil.clamp(volts, -12.0, 12.0))
    }

    fun setVelocity(radPerSec: Double) {
        io.setVelocity(radPerSec)
    }

    fun shoot() {
        val targetRadPerSec = Units.RotationsPerSecond.of(ShooterConstants.TARGET_VELOCITY_RPS).`in`(Units.RadiansPerSecond)
        setVelocity(targetRadPerSec)
    }

    fun stop() {
        setVoltage(0.0)
    }

    @AutoLogOutput
    fun atSpeed(): Boolean {
        val targetRadPerSec = Units.RotationsPerSecond.of(ShooterConstants.TARGET_VELOCITY_RPS).`in`(Units.RadiansPerSecond)
        val toleranceRadPerSec = Units.RotationsPerSecond.of(ShooterConstants.TOLERANCE_RPS).`in`(Units.RadiansPerSecond)
        return Math.abs(inputs.velocityRadPerSec - targetRadPerSec) < toleranceRadPerSec
    }
}
