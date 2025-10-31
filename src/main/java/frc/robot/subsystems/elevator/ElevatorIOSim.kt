package frc.robot.subsystems.elevator

import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.controller.PIDController
import edu.wpi.first.wpilibj.simulation.ElevatorSim
import frc.robot.subsystems.elevator.ElevatorIO.ElevatorIOInputs
import kotlin.math.abs

/**
 * Physics sim implementation of elevator IO using WPILib's ElevatorSim.
 * ElevatorSim automatically handles gravity compensation and physics simulation.
 */
class ElevatorIOSim : ElevatorIO {
    // Create elevator simulation using WPILib's ElevatorSim
    // ElevatorSim automatically handles gravity compensation
    private val elevatorSim: ElevatorSim = ElevatorSim(
        ElevatorConstants.GEARBOX,
        ElevatorConstants.GEAR_RATIO,
        ElevatorConstants.CARRIAGE_MASS_KG,
        ElevatorConstants.DRUM_RADIUS_METERS,
        ElevatorConstants.MIN_HEIGHT_METERS,
        ElevatorConstants.MAX_HEIGHT_METERS,
        true, // Simulate gravity
        ElevatorConstants.MIN_HEIGHT_METERS // Starting height
    )

    private var positionClosedLoop = false
    private var velocityClosedLoop = false
    private val positionController = PIDController(
        ElevatorConstants.KP,
        ElevatorConstants.KI,
        ElevatorConstants.KD
    )
    private val velocityController = PIDController(
        ElevatorConstants.VELOCITY_KP,
        0.0,
        ElevatorConstants.VELOCITY_KD
    )
    private var positionSetpoint = 0.0
    private var velocitySetpoint = 0.0
    private var appliedVolts = 0.0

    override fun updateInputs(inputs: ElevatorIOInputs?) {
        val inputsNonNull = inputs ?: return
        
        // Run closed-loop control
        if (positionClosedLoop) {
            val currentPositionMeters = elevatorSim.positionMeters
            appliedVolts = positionController.calculate(currentPositionMeters, positionSetpoint)
        } else if (velocityClosedLoop) {
            val currentVelocityMetersPerSec = elevatorSim.velocityMetersPerSecond
            appliedVolts = velocityController.calculate(currentVelocityMetersPerSec, velocitySetpoint)
        }
        // If neither closed loop is active and voltage is near zero, keep it at zero
        // ElevatorSim handles gravity compensation automatically when voltage is 0

        // Update simulation state
        elevatorSim.setInputVoltage(MathUtil.clamp(appliedVolts, -12.0, 12.0))
        elevatorSim.update(0.02)

        // Update inputs
        inputsNonNull.motorConnected = true
        inputsNonNull.positionMeters = elevatorSim.positionMeters
        inputsNonNull.velocityMetersPerSec = elevatorSim.velocityMetersPerSecond
        inputsNonNull.appliedVolts = appliedVolts
        inputsNonNull.currentAmps = abs(elevatorSim.getCurrentDrawAmps())
        
        // Hardware limit switches not simulated (always false)
        inputsNonNull.topLimitSwitch = false
        inputsNonNull.bottomLimitSwitch = false
        
        // Software limits based on position
        inputsNonNull.atTopLimit = inputsNonNull.positionMeters >= ElevatorConstants.MAX_HEIGHT_METERS
        inputsNonNull.atBottomLimit = inputsNonNull.positionMeters <= ElevatorConstants.MIN_HEIGHT_METERS
        
        // Reset controllers if not in closed loop
        if (!positionClosedLoop) {
            positionController.reset()
        }
        if (!velocityClosedLoop) {
            velocityController.reset()
        }
    }

    /**
     * Runs the elevator motor at the specified voltage.
     * 
     * @param volts Voltage to apply (-12 to 12)
     */
    override fun setVoltage(volts: Double) {
        positionClosedLoop = false
        velocityClosedLoop = false
        appliedVolts = volts
    }

    /**
     * Runs the elevator motor at the specified velocity.
     * 
     * @param velocityMetersPerSec Velocity in meters per second
     */
    override fun setVelocity(velocityMetersPerSec: Double) {
        velocityClosedLoop = true
        positionClosedLoop = false
        velocitySetpoint = velocityMetersPerSec
        velocityController.setSetpoint(velocityMetersPerSec)
    }

    /**
     * Runs the elevator motor to the specified position.
     * 
     * @param positionMeters Target position in meters. Will be clamped to valid range.
     */
    override fun setPosition(positionMeters: Double) {
        positionClosedLoop = true
        velocityClosedLoop = false
        positionSetpoint = MathUtil.clamp(
            positionMeters,
            ElevatorConstants.MIN_HEIGHT_METERS,
            ElevatorConstants.MAX_HEIGHT_METERS
        )
        positionController.setSetpoint(positionSetpoint)
    }
}

