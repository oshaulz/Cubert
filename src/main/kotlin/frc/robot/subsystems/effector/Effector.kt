package frc.robot.subsystems.effector

import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.littletonrobotics.junction.Logger

class Effector(private val io: EffectorIO) : SubsystemBase() {
    private val inputs = EffectorIOInputsAutoLogged()

    companion object {
        const val CUBE_DETECT_THRESHOLD_METERS = 0.2
        const val QUEUE_VOLTAGE = 6.0
        const val QUEUE_EJECT_VOLTAGE = -6.0
        const val SHOOT_VELOCITY_RPS = 80.0 // Placeholder
        const val PLACE_VELOCITY_RPS = 10.0 // Placeholder
    }

    override fun periodic() {
        io.updateInputs(inputs)
        Logger.processInputs("Effector", inputs)
    }

    fun setLauncherVoltage(volts: Double) {
        io.setLauncherVoltage(volts)
    }

    fun setQueueVoltage(volts: Double) {
        io.setQueueVoltage(volts)
    }
    
    fun setLauncherVelocity(velocityRps: Double) {
        io.setLauncherVelocity(velocityRps)
    }

    @org.littletonrobotics.junction.AutoLogOutput
    fun hasGamePieceEntry(): Boolean {
        return inputs.isEntryValid && inputs.entryDistanceMeters < CUBE_DETECT_THRESHOLD_METERS
    }
    
    @org.littletonrobotics.junction.AutoLogOutput
    fun hasGamePieceShooter(): Boolean {
        return inputs.isShooterValid && inputs.shooterDistanceMeters < CUBE_DETECT_THRESHOLD_METERS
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

    fun isAtVelocity(velocityRps: Double): Boolean {
        return Math.abs(inputs.launcherVelocityRps - velocityRps) < 5.0 // 5 RPS tolerance
    }
}
