package frc.robot.subsystems.effector

import edu.wpi.first.units.Units.Meters
import edu.wpi.first.units.Units.RotationsPerSecond
import edu.wpi.first.units.Units.Volts
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.units.measure.Voltage
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.littletonrobotics.junction.Logger
import kotlin.math.abs

/**
 * The Effector subsystem handles the launcher and queue mechanisms.
 * It manages game pieces entering, queueing, and launching.
 */
class Effector(private val io: EffectorIO) : SubsystemBase() {
    private val inputs = EffectorIOInputsAutoLogged()

    companion object {
        val CUBE_DETECT_THRESHOLD = Meters.of(0.2)
        val QUEUE_VOLTAGE = Volts.of(6.0)
        val QUEUE_EJECT_VOLTAGE = Volts.of(-6.0)
        val SHOOT_VELOCITY = RotationsPerSecond.of(80.0) // Placeholder
        val PLACE_VELOCITY = RotationsPerSecond.of(10.0) // Placeholder
    }

    override fun periodic() {
        io.updateInputs(inputs)
        Logger.processInputs("Effector", inputs)
    }

    /** Sets the launcher voltage. */
    fun setLauncherVoltage(volts: Voltage) {
        io.setLauncherVoltage(volts)
    }

    /** Sets the queue voltage. */
    fun setQueueVoltage(volts: Voltage) {
        io.setQueueVoltage(volts)
    }
    
    /** Sets the launcher velocity. */
    fun setLauncherVelocity(velocity: AngularVelocity) {
        io.setLauncherVelocity(velocity)
    }

    @org.littletonrobotics.junction.AutoLogOutput
    fun hasGamePieceEntry(): Boolean {
        return inputs.isEntryValid && inputs.entryDistanceMeters < CUBE_DETECT_THRESHOLD.`in`(Meters)
    }
    
    @org.littletonrobotics.junction.AutoLogOutput
    fun hasGamePieceShooter(): Boolean {
        return inputs.isShooterValid && inputs.shooterDistanceMeters < CUBE_DETECT_THRESHOLD.`in`(Meters)
    }
    
    @org.littletonrobotics.junction.AutoLogOutput
    fun isFull(): Boolean {
        return hasGamePieceEntry() && hasGamePieceShooter()
    }
    
    @org.littletonrobotics.junction.AutoLogOutput
    fun isEmpty(): Boolean {
        return !hasGamePieceEntry() && !hasGamePieceShooter()
    }
    
    @org.littletonrobotics.junction.AutoLogOutput
    fun hasCube(): Boolean {
        return hasGamePieceEntry() || hasGamePieceShooter()
    }

    fun isAtVelocity(velocity: AngularVelocity): Boolean {
        return abs(inputs.launcherVelocityRps - velocity.`in`(RotationsPerSecond)) < 5.0 // 5 RPS tolerance
    }
}
