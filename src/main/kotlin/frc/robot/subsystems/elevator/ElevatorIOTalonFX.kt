package frc.robot.subsystems.elevator

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.*
import com.ctre.phoenix6.hardware.ParentDevice
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.NeutralModeValue
import edu.wpi.first.math.filter.Debouncer
import edu.wpi.first.units.measure.Current
import edu.wpi.first.units.measure.Voltage
import edu.wpi.first.wpilibj.DigitalInput
import frc.robot.generated.TunerConstants
import frc.robot.subsystems.elevator.ElevatorIO.ElevatorIOInputs
import frc.robot.util.PhoenixUtil

/**
 * Elevator IO implementation for Talon FX motor controller.
 * 
 * Device configuration and other behaviors can be customized here.
 * Supports hardware limit switches if connected to DIO ports.
 */
class ElevatorIOTalonFX : ElevatorIO {
    // Hardware objects
    private val motor: TalonFX
    
    // Hardware limit switches (null if not connected)
    private val topLimitSwitch: DigitalInput? = if (ElevatorConstants.TOP_LIMIT_SWITCH_DIO >= 0) {
        DigitalInput(ElevatorConstants.TOP_LIMIT_SWITCH_DIO)
    } else {
        null
    }
    
    private val bottomLimitSwitch: DigitalInput? = if (ElevatorConstants.BOTTOM_LIMIT_SWITCH_DIO >= 0) {
        DigitalInput(ElevatorConstants.BOTTOM_LIMIT_SWITCH_DIO)
    } else {
        null
    }

    // Control requests
    private val voltageRequest = VoltageOut(0.0)
    private val positionRequest = PositionVoltage(0.0)
    private val velocityRequest = VelocityVoltage(0.0)

    // Status signals
    private val position: com.ctre.phoenix6.StatusSignal<edu.wpi.first.units.measure.Angle?>
    private val velocity: com.ctre.phoenix6.StatusSignal<edu.wpi.first.units.measure.AngularVelocity?>
    private val appliedVolts: com.ctre.phoenix6.StatusSignal<Voltage?>
    private val current: com.ctre.phoenix6.StatusSignal<Current?>

    // Connection debouncer
    private val motorConnectedDebounce = Debouncer(0.5)

    // Control mode tracking
    private var positionClosedLoop = false
    private var velocityClosedLoop = false

    init {
        val drivetrainConstants = TunerConstants.DrivetrainConstants 
            ?: throw IllegalStateException("DrivetrainConstants are null")
        
        motor = TalonFX(ElevatorConstants.MOTOR_ID, drivetrainConstants.CANBusName)

        // Configure motor
        val config = TalonFXConfiguration()
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake
        config.Slot0.kP = ElevatorConstants.KP
        config.Slot0.kI = ElevatorConstants.KI
        config.Slot0.kD = ElevatorConstants.KD
        config.Slot0.kV = ElevatorConstants.KV
        config.Feedback.SensorToMechanismRatio = ElevatorConstants.GEAR_RATIO
        config.MotorOutput.Inverted = ElevatorConstants.INVERTED
        config.CurrentLimits.StatorCurrentLimit = ElevatorConstants.CURRENT_LIMIT
        config.CurrentLimits.StatorCurrentLimitEnable = true
        config.MotionMagic.MotionMagicCruiseVelocity = ElevatorConstants.CRUISE_VELOCITY
        config.MotionMagic.MotionMagicAcceleration = ElevatorConstants.ACCELERATION
        PhoenixUtil.tryUntilOk(5) { motor.configurator.apply(config, 0.25) }
        PhoenixUtil.tryUntilOk(5) { motor.setPosition(0.0, 0.25) }

        // Create status signals
        position = motor.position
        velocity = motor.velocity
        appliedVolts = motor.motorVoltage
        current = motor.statorCurrent

        // Configure periodic frames
        BaseStatusSignal.setUpdateFrequencyForAll(50.0, position, velocity, appliedVolts, current)
        ParentDevice.optimizeBusUtilizationForAll(motor)
    }

    override fun updateInputs(inputs: ElevatorIOInputs?) {
        val inputsNonNull = inputs ?: return
        
        // Refresh all signals
        val status = BaseStatusSignal.refreshAll(position, velocity, appliedVolts, current)

        // Update inputs
        inputsNonNull.motorConnected = motorConnectedDebounce.calculate(status.isOK)
        
        // Convert rotations to meters (assuming drum/winch with certain radius)
        // The TalonFX position is in mechanism rotations (drum rotations) due to SensorToMechanismRatio
        // Linear distance = rotations * circumference = rotations * 2π * radius
        val positionRotations = position.valueAsDouble
        inputsNonNull.positionMeters = positionRotations * 2.0 * Math.PI * ElevatorConstants.DRUM_RADIUS_METERS
        
        val velocityRotationsPerSec = velocity.valueAsDouble
        inputsNonNull.velocityMetersPerSec = velocityRotationsPerSec * 2.0 * Math.PI * ElevatorConstants.DRUM_RADIUS_METERS
        
        inputsNonNull.appliedVolts = appliedVolts.valueAsDouble
        inputsNonNull.currentAmps = current.valueAsDouble
        
        // Update hardware limit switches (if connected)
        inputsNonNull.topLimitSwitch = topLimitSwitch?.get() ?: false
        inputsNonNull.bottomLimitSwitch = bottomLimitSwitch?.get() ?: false
        
        // Update software limits based on position (always check these)
        inputsNonNull.atTopLimit = inputsNonNull.positionMeters >= ElevatorConstants.MAX_HEIGHT_METERS || inputsNonNull.topLimitSwitch
        inputsNonNull.atBottomLimit = inputsNonNull.positionMeters <= ElevatorConstants.MIN_HEIGHT_METERS || inputsNonNull.bottomLimitSwitch
    }

    override fun setVoltage(volts: Double) {
        positionClosedLoop = false
        velocityClosedLoop = false
        motor.setControl(voltageRequest.withOutput(volts))
    }

    override fun setVelocity(velocityMetersPerSec: Double) {
        // Convert linear velocity to drum rotational velocity
        // velocity (m/s) = angular velocity (rot/s) * circumference
        // angular velocity = velocity / (2π * radius)
        val velocityRotationsPerSec = velocityMetersPerSec / (2.0 * Math.PI * ElevatorConstants.DRUM_RADIUS_METERS)
        positionClosedLoop = false
        velocityClosedLoop = true
        motor.setControl(velocityRequest.withVelocity(velocityRotationsPerSec))
    }

    /**
     * Runs the elevator motor to the specified position in meters.
     * 
     * @param positionMeters Target position in meters. Will be clamped to valid range by the subsystem.
     */
    override fun setPosition(positionMeters: Double) {
        // Convert linear position to drum rotational position
        // position (m) = rotations * circumference = rotations * 2π * radius
        // rotations = position / (2π * radius)
        val positionRotations = positionMeters / (2.0 * Math.PI * ElevatorConstants.DRUM_RADIUS_METERS)
        positionClosedLoop = true
        velocityClosedLoop = false
        motor.setControl(positionRequest.withPosition(positionRotations))
    }
}

