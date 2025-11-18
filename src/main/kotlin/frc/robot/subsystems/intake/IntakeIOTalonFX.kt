package frc.robot.subsystems.intake

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.StatusSignal
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.MotionMagicVoltage
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.hardware.ParentDevice
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.NeutralModeValue
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.units.measure.Current
import edu.wpi.first.units.measure.Voltage
import frc.robot.generated.TunerConstants
import frc.robot.util.PhoenixUtil

import edu.wpi.first.units.Units

import frc.robot.subsystems.intake.IntakeIOInputs

class IntakeIOTalonFX : IntakeIO {
    private val pivotMotor: TalonFX
    private val rollerMotor: TalonFX

    private val pivotVoltageRequest = VoltageOut(0.0)
    private val pivotPositionRequest = MotionMagicVoltage(0.0)
    private val rollerVoltageRequest = VoltageOut(0.0)

    // Signals
    private val pivotPosition: StatusSignal<Angle?>
    private val pivotVelocity: StatusSignal<AngularVelocity?>
    private val pivotAppliedVolts: StatusSignal<Voltage?>
    private val pivotCurrent: StatusSignal<Current?>
    
    private val rollerVelocity: StatusSignal<AngularVelocity?>
    private val rollerAppliedVolts: StatusSignal<Voltage?>
    private val rollerCurrent: StatusSignal<Current?>

    init {
        val canBus = TunerConstants.DrivetrainConstants?.CANBusName ?: "rio"

        // Pivot Config
        pivotMotor = TalonFX(IntakeConstants.PIVOT_MOTOR_ID, canBus)
        val pivotConfig = TalonFXConfiguration()
        pivotConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake
        pivotConfig.MotorOutput.Inverted = IntakeConstants.PIVOT_INVERTED
        pivotConfig.Slot0.kP = IntakeConstants.PIVOT_KP
        pivotConfig.Slot0.kI = IntakeConstants.PIVOT_KI
        pivotConfig.Slot0.kD = IntakeConstants.PIVOT_KD
        pivotConfig.Slot0.kV = IntakeConstants.PIVOT_KV
        pivotConfig.Slot0.kA = IntakeConstants.PIVOT_KA
        pivotConfig.Slot0.kS = IntakeConstants.PIVOT_KS
        pivotConfig.Slot0.kG = IntakeConstants.PIVOT_KG
        pivotConfig.Feedback.SensorToMechanismRatio = IntakeConstants.PIVOT_GEAR_RATIO
        pivotConfig.CurrentLimits.StatorCurrentLimit = IntakeConstants.PIVOT_CURRENT_LIMIT
        pivotConfig.CurrentLimits.StatorCurrentLimitEnable = true
        
        // Motion Magic Config
        pivotConfig.MotionMagic.MotionMagicCruiseVelocity = IntakeConstants.PIVOT_MM_CRUISE_VELOCITY
        pivotConfig.MotionMagic.MotionMagicAcceleration = IntakeConstants.PIVOT_MM_ACCELERATION
        pivotConfig.MotionMagic.MotionMagicJerk = IntakeConstants.PIVOT_MM_JERK
        
        PhoenixUtil.tryUntilOk(5) { pivotMotor.configurator.apply(pivotConfig) }
        PhoenixUtil.tryUntilOk(5) { pivotMotor.setPosition(IntakeConstants.PIVOT_STOW_RAD / (2 * Math.PI)) } // Assume starts stowed

        // Roller Config
        rollerMotor = TalonFX(IntakeConstants.ROLLER_MOTOR_ID, canBus)
        val rollerConfig = TalonFXConfiguration()
        rollerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast
        rollerConfig.MotorOutput.Inverted = IntakeConstants.ROLLER_INVERTED
        rollerConfig.CurrentLimits.StatorCurrentLimit = IntakeConstants.ROLLER_CURRENT_LIMIT
        rollerConfig.CurrentLimits.StatorCurrentLimitEnable = true
        
        PhoenixUtil.tryUntilOk(5) { rollerMotor.configurator.apply(rollerConfig) }

        // Signals
        pivotPosition = pivotMotor.position
        pivotVelocity = pivotMotor.velocity
        pivotAppliedVolts = pivotMotor.motorVoltage
        pivotCurrent = pivotMotor.statorCurrent

        rollerVelocity = rollerMotor.velocity
        rollerAppliedVolts = rollerMotor.motorVoltage
        rollerCurrent = rollerMotor.statorCurrent

        BaseStatusSignal.setUpdateFrequencyForAll(
            50.0,
            pivotPosition, pivotVelocity, pivotAppliedVolts, pivotCurrent,
            rollerVelocity, rollerAppliedVolts, rollerCurrent
        )
        ParentDevice.optimizeBusUtilizationForAll(pivotMotor, rollerMotor)
    }

    override fun updateInputs(inputs: IntakeIOInputs) {
        BaseStatusSignal.refreshAll(
            pivotPosition, pivotVelocity, pivotAppliedVolts, pivotCurrent,
            rollerVelocity, rollerAppliedVolts, rollerCurrent
        )

        inputs.pivotPositionRad = Units.Rotations.of(pivotPosition.valueAsDouble).`in`(Units.Radians)
        inputs.pivotVelocityRadPerSec = Units.RotationsPerSecond.of(pivotVelocity.valueAsDouble).`in`(Units.RadiansPerSecond)
        inputs.pivotAppliedVolts = pivotAppliedVolts.valueAsDouble
        inputs.pivotCurrentAmps = pivotCurrent.valueAsDouble
        
        inputs.rollerVelocityRadPerSec = Units.RotationsPerSecond.of(rollerVelocity.valueAsDouble).`in`(Units.RadiansPerSecond)
        inputs.rollerAppliedVolts = rollerAppliedVolts.valueAsDouble
        inputs.rollerCurrentAmps = rollerCurrent.valueAsDouble
    }

    override fun setPivotVoltage(volts: Double) {
        pivotMotor.setControl(pivotVoltageRequest.withOutput(volts))
    }

    override fun setPivotPosition(rad: Double) {
        val rotations = Units.Radians.of(rad).`in`(Units.Rotations)
        pivotMotor.setControl(pivotPositionRequest.withPosition(rotations))
    }

    override fun setRollerVoltage(volts: Double) {
        rollerMotor.setControl(rollerVoltageRequest.withOutput(volts))
    }
}
