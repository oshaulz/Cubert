package frc.robot.subsystems.shooter

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.StatusSignal
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.VelocityVoltage
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.hardware.ParentDevice
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.NeutralModeValue
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.units.measure.Current
import edu.wpi.first.units.measure.Voltage
import frc.robot.generated.TunerConstants
import frc.robot.util.PhoenixUtil

import edu.wpi.first.units.Units

import frc.robot.subsystems.shooter.ShooterIOInputs

class ShooterIOTalonFX : ShooterIO {
    private val motor: TalonFX
    private val voltageRequest = VoltageOut(0.0)
    private val velocityRequest = VelocityVoltage(0.0)

    private val velocity: StatusSignal<AngularVelocity?>
    private val appliedVolts: StatusSignal<Voltage?>
    private val current: StatusSignal<Current?>

    init {
        val canBus = TunerConstants.DrivetrainConstants?.CANBusName ?: "rio"
        motor = TalonFX(ShooterConstants.MOTOR_ID, canBus)

        val config = TalonFXConfiguration()
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast
        config.MotorOutput.Inverted = ShooterConstants.INVERTED
        config.Slot0.kP = ShooterConstants.KP
        config.Slot0.kI = ShooterConstants.KI
        config.Slot0.kD = ShooterConstants.KD
        config.Slot0.kV = ShooterConstants.KV
        config.CurrentLimits.StatorCurrentLimit = ShooterConstants.CURRENT_LIMIT
        config.CurrentLimits.StatorCurrentLimitEnable = true

        PhoenixUtil.tryUntilOk(5) { motor.configurator.apply(config) }

        velocity = motor.velocity
        appliedVolts = motor.motorVoltage
        current = motor.statorCurrent

        BaseStatusSignal.setUpdateFrequencyForAll(50.0, velocity, appliedVolts, current)
        ParentDevice.optimizeBusUtilizationForAll(motor)
    }

    override fun updateInputs(inputs: ShooterIOInputs) {
        BaseStatusSignal.refreshAll(velocity, appliedVolts, current)

        inputs.velocityRadPerSec = Units.RotationsPerSecond.of(velocity.valueAsDouble).`in`(Units.RadiansPerSecond)
        inputs.appliedVolts = appliedVolts.valueAsDouble
        inputs.currentAmps = current.valueAsDouble
    }

    override fun setVoltage(volts: Double) {
        motor.setControl(voltageRequest.withOutput(volts))
    }

    override fun setVelocity(radPerSec: Double) {
        val rotationsPerSec = Units.RadiansPerSecond.of(radPerSec).`in`(Units.RotationsPerSecond)
        motor.setControl(velocityRequest.withVelocity(rotationsPerSec))
    }
}
