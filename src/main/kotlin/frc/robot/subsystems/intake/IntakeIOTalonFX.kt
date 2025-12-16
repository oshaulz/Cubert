package frc.robot.subsystems.intake

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.MotionMagicVoltage
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import edu.wpi.first.units.Units.Rotations
import edu.wpi.first.units.Units.Volts
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Voltage
import frc.robot.Constants

/**
 * TalonFX implementation of the Intake IO.
 */
class IntakeIOTalonFX : IntakeIO {
    private val pivotMotor = TalonFX(Constants.Intake.PIVOT_ID)
    private val rollerMotor = TalonFX(Constants.Intake.ROLLER_ID)

    private val pivotVoltageControl = VoltageOut(0.0)
    private val rollerVoltageControl = VoltageOut(0.0)
    private val pivotPositionControl = MotionMagicVoltage(0.0)

    private val pivotPosition = pivotMotor.position
    private val pivotVelocity = pivotMotor.velocity
    private val pivotAppliedVolts = pivotMotor.motorVoltage
    private val pivotCurrent = pivotMotor.supplyCurrent
    private val pivotTemp = pivotMotor.deviceTemp

    private val rollerVelocity = rollerMotor.velocity
    private val rollerAppliedVolts = rollerMotor.motorVoltage
    private val rollerCurrent = rollerMotor.supplyCurrent
    private val rollerTemp = rollerMotor.deviceTemp

    init {
        val pivotConfig = TalonFXConfiguration()
        pivotConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive
        pivotConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake
        pivotConfig.Slot0.kP = 12.0 // Placeholder tuning
        pivotConfig.Slot0.kI = 0.0
        pivotConfig.Slot0.kD = 0.0
        pivotConfig.Slot0.kV = 0.0
        pivotConfig.Slot0.kS = 0.0
        pivotConfig.Slot0.kG = 0.0
        pivotConfig.Slot0.kA = 0.0
        pivotConfig.MotionMagic.MotionMagicCruiseVelocity = 10.0 // RPS
        pivotConfig.MotionMagic.MotionMagicAcceleration = 20.0 // RPS/s
        pivotConfig.MotionMagic.MotionMagicExpo_kV = 0.12 // Placeholder
        pivotConfig.MotionMagic.MotionMagicExpo_kA = 0.1 // Placeholder
        pivotConfig.Feedback.SensorToMechanismRatio = Constants.Intake.PIVOT_GEAR_RATIO
        pivotMotor.configurator.apply(pivotConfig)

        val rollerConfig = TalonFXConfiguration()
        rollerConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive
        rollerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast
        rollerConfig.Feedback.SensorToMechanismRatio = Constants.Intake.ROLLER_GEAR_RATIO
        rollerMotor.configurator.apply(rollerConfig)

        BaseStatusSignal.setUpdateFrequencyForAll(
            50.0,
            pivotPosition, pivotVelocity, pivotAppliedVolts, pivotCurrent, pivotTemp,
            rollerVelocity, rollerAppliedVolts, rollerCurrent, rollerTemp
        )
        pivotMotor.optimizeBusUtilization()
        rollerMotor.optimizeBusUtilization()
    }

    override fun updateInputs(inputs: IntakeIO.IntakeIOInputs) {
        BaseStatusSignal.refreshAll(
            pivotPosition, pivotVelocity, pivotAppliedVolts, pivotCurrent, pivotTemp,
            rollerVelocity, rollerAppliedVolts, rollerCurrent, rollerTemp
        )

        inputs.pivotPositionRot = pivotPosition.valueAsDouble
        inputs.pivotVelocityRps = pivotVelocity.valueAsDouble
        inputs.pivotAppliedVolts = pivotAppliedVolts.valueAsDouble
        inputs.pivotCurrentAmps = pivotCurrent.valueAsDouble
        inputs.pivotTempCelcius = pivotTemp.valueAsDouble

        inputs.rollerVelocityRps = rollerVelocity.valueAsDouble
        inputs.rollerAppliedVolts = rollerAppliedVolts.valueAsDouble
        inputs.rollerCurrentAmps = rollerCurrent.valueAsDouble
        inputs.rollerTempCelcius = rollerTemp.valueAsDouble
    }

    override fun setPivotVoltage(volts: Voltage) {
        pivotMotor.setControl(pivotVoltageControl.withOutput(volts.`in`(Volts)))
    }

    override fun setRollerVoltage(volts: Voltage) {
        rollerMotor.setControl(rollerVoltageControl.withOutput(volts.`in`(Volts)))
    }

    override fun setPivotPosition(position: Angle) {
        pivotMotor.setControl(pivotPositionControl.withPosition(position.`in`(Rotations)))
    }
}
