package frc.robot.subsystems.effector

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.VelocityVoltage
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.hardware.CANrange
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import edu.wpi.first.units.Units.RotationsPerSecond
import edu.wpi.first.units.Units.Volts
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.units.measure.Voltage
import frc.robot.Constants

/**
 * TalonFX implementation of the Effector IO.
 */
class EffectorIOTalonFX : EffectorIO {
    private val launcherMotor = TalonFX(Constants.Effector.LAUNCHER_ID)
    private val queueMotor = TalonFX(Constants.Effector.QUEUE_ID)
    private val entrySensor = CANrange(Constants.Effector.ENTRY_SENSOR_ID)
    private val shooterSensor = CANrange(Constants.Effector.SHOOTER_SENSOR_ID)

    private val voltageControl = VoltageOut(0.0)
    private val velocityControl = VelocityVoltage(0.0)

    private val launcherVelocity = launcherMotor.velocity
    private val launcherAppliedVolts = launcherMotor.motorVoltage
    private val launcherCurrent = launcherMotor.supplyCurrent
    private val launcherTemp = launcherMotor.deviceTemp

    private val queueVelocity = queueMotor.velocity
    private val queueAppliedVolts = queueMotor.motorVoltage
    private val queueCurrent = queueMotor.supplyCurrent
    private val queueTemp = queueMotor.deviceTemp
    
    private val entryDistance = entrySensor.distance
    private val shooterDistance = shooterSensor.distance

    init {
        val launcherConfig = TalonFXConfiguration()
        launcherConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive
        launcherConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast
        launcherConfig.Slot0.kP = 0.1 // Placeholder
        launcherConfig.Slot0.kV = 0.12 // Placeholder
        launcherMotor.configurator.apply(launcherConfig)

        val queueConfig = TalonFXConfiguration()
        queueConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive
        queueConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake
        queueMotor.configurator.apply(queueConfig)

        BaseStatusSignal.setUpdateFrequencyForAll(
            50.0,
            launcherVelocity, launcherAppliedVolts, launcherCurrent, launcherTemp,
            queueVelocity, queueAppliedVolts, queueCurrent, queueTemp,
            entryDistance, shooterDistance
        )
        launcherMotor.optimizeBusUtilization()
        queueMotor.optimizeBusUtilization()
    }

    override fun updateInputs(inputs: EffectorIO.EffectorIOInputs) {
        BaseStatusSignal.refreshAll(
            launcherVelocity, launcherAppliedVolts, launcherCurrent, launcherTemp,
            queueVelocity, queueAppliedVolts, queueCurrent, queueTemp,
            entryDistance, shooterDistance
        )

        inputs.launcherVelocityRps = launcherVelocity.valueAsDouble
        inputs.launcherAppliedVolts = launcherAppliedVolts.valueAsDouble
        inputs.launcherCurrentAmps = launcherCurrent.valueAsDouble
        inputs.launcherTempCelcius = launcherTemp.valueAsDouble

        inputs.queueVelocityRps = queueVelocity.valueAsDouble
        inputs.queueAppliedVolts = queueAppliedVolts.valueAsDouble
        inputs.queueCurrentAmps = queueCurrent.valueAsDouble
        inputs.queueTempCelcius = queueTemp.valueAsDouble
        
        inputs.entryDistanceMeters = entryDistance.valueAsDouble
        inputs.isEntryValid = entryDistance.status.isOK
        inputs.shooterDistanceMeters = shooterDistance.valueAsDouble
        inputs.isShooterValid = shooterDistance.status.isOK
    }

    override fun setLauncherVoltage(volts: Voltage) {
        launcherMotor.setControl(voltageControl.withOutput(volts.`in`(Volts)))
    }

    override fun setQueueVoltage(volts: Voltage) {
        queueMotor.setControl(voltageControl.withOutput(volts.`in`(Volts)))
    }
    
    override fun setLauncherVelocity(velocity: AngularVelocity) {
        launcherMotor.setControl(velocityControl.withVelocity(velocity.`in`(RotationsPerSecond)))
    }
}
