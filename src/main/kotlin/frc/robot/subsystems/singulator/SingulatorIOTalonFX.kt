package frc.robot.subsystems.singulator

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.hardware.CANrange
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import edu.wpi.first.units.Units.Volts
import edu.wpi.first.units.measure.Voltage
import frc.robot.Constants

/**
 * TalonFX implementation of the Singulator IO.
 */
class SingulatorIOTalonFX : SingulatorIO {
    private val rollerMotor = TalonFX(Constants.Singulator.ROLLER_ID)
    private val distanceSensor = CANrange(Constants.Singulator.CANRANGE_ID)

    private val voltageControl = VoltageOut(0.0)

    private val rollerVelocity = rollerMotor.velocity
    private val rollerAppliedVolts = rollerMotor.motorVoltage
    private val rollerCurrent = rollerMotor.supplyCurrent
    private val rollerTemp = rollerMotor.deviceTemp
    
    private val distance = distanceSensor.distance

    init {
        val rollerConfig = TalonFXConfiguration()
        rollerConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive
        rollerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast
        rollerMotor.configurator.apply(rollerConfig)

        BaseStatusSignal.setUpdateFrequencyForAll(
            50.0,
            rollerVelocity, rollerAppliedVolts, rollerCurrent, rollerTemp,
            distance
        )
        
        rollerMotor.optimizeBusUtilization()
    }

    override fun updateInputs(inputs: SingulatorIO.SingulatorIOInputs) {
        BaseStatusSignal.refreshAll(
            rollerVelocity, rollerAppliedVolts, rollerCurrent, rollerTemp,
            distance
        )

        inputs.rollerVelocityRps = rollerVelocity.valueAsDouble
        inputs.rollerAppliedVolts = rollerAppliedVolts.valueAsDouble
        inputs.rollerCurrentAmps = rollerCurrent.valueAsDouble
        inputs.rollerTempCelcius = rollerTemp.valueAsDouble

        inputs.distanceMeters = distance.valueAsDouble
        inputs.isRangeValid = distance.status.isOK
    }

    override fun setRollerVoltage(volts: Voltage) {
        rollerMotor.setControl(voltageControl.withOutput(volts.`in`(Volts)))
    }
}
