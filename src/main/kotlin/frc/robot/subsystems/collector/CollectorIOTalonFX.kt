package frc.robot.subsystems.collector

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.StatusSignal
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.hardware.ParentDevice
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.NeutralModeValue
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.units.measure.Current
import edu.wpi.first.units.measure.Voltage
import edu.wpi.first.wpilibj.DigitalInput
import frc.robot.generated.TunerConstants
import frc.robot.util.PhoenixUtil

import edu.wpi.first.units.Units

import frc.robot.subsystems.collector.CollectorIOInputs

class CollectorIOTalonFX : CollectorIO {
    private val motor: TalonFX
    private val voltageRequest = VoltageOut(0.0)
    private val beamBreak = DigitalInput(0) // Placeholder DIO port

    private val velocity: StatusSignal<AngularVelocity?>
    private val appliedVolts: StatusSignal<Voltage?>
    private val current: StatusSignal<Current?>

    init {
        val canBus = TunerConstants.DrivetrainConstants?.CANBusName ?: "rio"
        motor = TalonFX(CollectorConstants.MOTOR_ID, canBus)

        val config = TalonFXConfiguration()
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake
        config.MotorOutput.Inverted = CollectorConstants.INVERTED
        config.CurrentLimits.StatorCurrentLimit = CollectorConstants.CURRENT_LIMIT
        config.CurrentLimits.StatorCurrentLimitEnable = true

        PhoenixUtil.tryUntilOk(5) { motor.configurator.apply(config) }

        velocity = motor.velocity
        appliedVolts = motor.motorVoltage
        current = motor.statorCurrent

        BaseStatusSignal.setUpdateFrequencyForAll(50.0, velocity, appliedVolts, current)
        ParentDevice.optimizeBusUtilizationForAll(motor)
    }

    override fun updateInputs(inputs: CollectorIOInputs) {
        BaseStatusSignal.refreshAll(velocity, appliedVolts, current)

        inputs.velocityRadPerSec = Units.RotationsPerSecond.of(velocity.valueAsDouble).`in`(Units.RadiansPerSecond)
        inputs.appliedVolts = appliedVolts.valueAsDouble
        inputs.currentAmps = current.valueAsDouble
        inputs.objectDetected = !beamBreak.get() // Assuming beam break is normally closed or open? usually low when blocked? 
        // Standard beam break: True (High) when clear, False (Low) when blocked.
        // So objectDetected = !get()
    }

    override fun setVoltage(volts: Double) {
        motor.setControl(voltageRequest.withOutput(volts))
    }
}
