package frc.robot.subsystems.elevator

import edu.wpi.first.math.MathUtil
import edu.wpi.first.units.Units
import edu.wpi.first.units.measure.Voltage
import edu.wpi.first.wpilibj.Alert
import edu.wpi.first.wpilibj.Alert.AlertType
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Mechanism
import frc.robot.Constants
import org.littletonrobotics.junction.AutoLogOutput
import org.littletonrobotics.junction.Logger
import org.littletonrobotics.junction.inputs.LoggableInputs
import kotlin.math.abs

/**
 * Elevator subsystem for controlling the elevator mechanism.
 * 
 * Supports position control, velocity control, and manual voltage control.
 * Automatically respects limit switches (both hardware and software limits).
 * Provides preset positions for common elevator heights.
 */
class Elevator(
    private val io: ElevatorIO
) : SubsystemBase() {
    private val inputs = ElevatorIO.ElevatorIOInputs()
    private val motorDisconnectedAlert = Alert("Disconnected elevator motor.", AlertType.kError)
    
    private val sysId: SysIdRoutine

    init {
        // Configure SysId
        sysId = SysIdRoutine(
            SysIdRoutine.Config(
                null,
                null,
                null
            ) { state: SysIdRoutineLog.State? ->
                Logger.recordOutput(
                    "Elevator/SysIdState",
                    state.toString()
                )
            },
            Mechanism(
                { voltage: Voltage? -> voltage?.let { runCharacterization(it.`in`(Units.Volts)) } },
                null,
                this
            )
        )
    }

    override fun periodic() {
        io.updateInputs(inputs)
        (inputs as? LoggableInputs)?.let {
            Logger.processInputs("Elevator", it)
        }

        // Stop moving when disabled
        if (DriverStation.isDisabled()) {
            stop()
        }

        // Update alerts
        motorDisconnectedAlert.set(!inputs.motorConnected && Constants.currentMode != Constants.Mode.SIM)
    }

    /**
     * Runs the elevator at the specified voltage.
     *
     * @param volts Voltage to apply (-12 to 12). Will be clamped to valid range.
     *              Automatically stops if trying to move past limit switches.
     */
    fun setVoltage(volts: Double) {
        val clampedVolts = MathUtil.clamp(volts, -12.0, 12.0)
        
        // Respect limit switches - prevent movement past limits
        if (inputs.atTopLimit && clampedVolts > 0) {
            Logger.recordOutput("Elevator/LimitReached", "Top limit reached, stopping")
            io.setVoltage(0.0)
            return
        }
        if (inputs.atBottomLimit && clampedVolts < 0) {
            Logger.recordOutput("Elevator/LimitReached", "Bottom limit reached, stopping")
            io.setVoltage(0.0)
            return
        }
        
        io.setVoltage(clampedVolts)
    }

    /**
     * Runs the elevator at the specified velocity.
     *
     * @param velocityMetersPerSec Velocity in meters per second.
     *                              Positive values move up, negative values move down.
     *                              Automatically stops if trying to move past limit switches.
     */
    fun setVelocity(velocityMetersPerSec: Double) {
        // Respect limit switches - prevent movement past limits
        if (inputs.atTopLimit && velocityMetersPerSec > 0) {
            Logger.recordOutput("Elevator/LimitReached", "Top limit reached, stopping")
            io.setVelocity(0.0)
            return
        }
        if (inputs.atBottomLimit && velocityMetersPerSec < 0) {
            Logger.recordOutput("Elevator/LimitReached", "Bottom limit reached, stopping")
            io.setVelocity(0.0)
            return
        }
        
        io.setVelocity(velocityMetersPerSec)
    }

    /**
     * Runs the elevator to the specified position using closed-loop control.
     *
     * @param positionMeters Target position in meters. Will be clamped to valid range [MIN_HEIGHT_METERS, MAX_HEIGHT_METERS].
     * @throws IllegalStateException if position is out of valid range (after clamping)
     */
    fun setPosition(positionMeters: Double) {
        val clampedPosition = MathUtil.clamp(
            positionMeters,
            ElevatorConstants.MIN_HEIGHT_METERS,
            ElevatorConstants.MAX_HEIGHT_METERS
        )
        
        // Log if position was clamped
        if (positionMeters != clampedPosition) {
            Logger.recordOutput(
                "Elevator/PositionClamped",
                "Requested: $positionMeters, Clamped to: $clampedPosition"
            )
        }
        
        // Check if already at target (within deadband)
        if (abs(inputs.positionMeters - clampedPosition) < ElevatorConstants.POSITION_DEADBAND_METERS) {
            stop()
            return
        }
        
        io.setPosition(clampedPosition)
    }

    /**
     * Runs the elevator with a constant voltage for characterization.
     */
    fun runCharacterization(output: Double) {
        setVoltage(output)
    }

    /** Stops the elevator. */
    fun stop() {
        io.setVoltage(0.0)
    }

    /**
     * Moves the elevator up at a constant speed.
     * Uses the speed defined in ElevatorConstants.SPEED_METERS_PER_SEC.
     */
    fun moveUp() {
        setVelocity(ElevatorConstants.SPEED_METERS_PER_SEC)
    }

    /**
     * Moves the elevator down at a constant speed.
     * Uses the speed defined in ElevatorConstants.SPEED_METERS_PER_SEC.
     */
    fun moveDown() {
        setVelocity(-ElevatorConstants.SPEED_METERS_PER_SEC)
    }
    
    /**
     * Moves the elevator to a preset position.
     * 
     * @param preset One of the preset positions from ElevatorConstants.Presets
     */
    fun goToPreset(preset: Double) {
        setPosition(preset)
    }
    
    /**
     * Moves the elevator to the bottom preset position.
     */
    fun goToBottom() {
        goToPreset(ElevatorConstants.Presets.BOTTOM)
    }
    
    /**
     * Moves the elevator to the middle preset position.
     */
    fun goToMid() {
        goToPreset(ElevatorConstants.Presets.MID)
    }
    
    /**
     * Moves the elevator to the top preset position.
     */
    fun goToTop() {
        goToPreset(ElevatorConstants.Presets.TOP)
    }

    /** Returns a command to run a quasistatic test in the specified direction. */
    fun sysIdQuasistatic(direction: SysIdRoutine.Direction?): Command? {
        return run(Runnable { runCharacterization(0.0) })
            .withTimeout(1.0)
            .andThen(sysId.quasistatic(direction))
    }

    /** Returns a command to run a dynamic test in the specified direction. */
    fun sysIdDynamic(direction: SysIdRoutine.Direction?): Command? {
        return run(Runnable { runCharacterization(0.0) })
            .withTimeout(1.0)
            .andThen(sysId.dynamic(direction))
    }

    @get:AutoLogOutput(key = "Elevator/Position")
    val positionMeters: Double
        /** Returns the current elevator position in meters. */
        get() = inputs.positionMeters

    @get:AutoLogOutput(key = "Elevator/Velocity")
    val velocityMetersPerSec: Double
        /** Returns the current elevator velocity in meters per second. */
        get() = inputs.velocityMetersPerSec

    val atTopLimit: Boolean
        /** Returns whether the elevator is at the top limit. */
        get() = inputs.atTopLimit

    val atBottomLimit: Boolean
        /** Returns whether the elevator is at the bottom limit. */
        get() = inputs.atBottomLimit

    /**
     * Returns whether the elevator is at the top hardware limit switch.
     */
    val atTopHardwareLimit: Boolean
        get() = inputs.topLimitSwitch

    /**
     * Returns whether the elevator is at the bottom hardware limit switch.
     */
    val atBottomHardwareLimit: Boolean
        get() = inputs.bottomLimitSwitch
}

