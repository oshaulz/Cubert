package frc.robot.subsystems.effector

import edu.wpi.first.units.Units.RotationsPerSecond
import edu.wpi.first.units.Units.Volts
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands

/**
 * Commands for the Effector subsystem.
 */
object EffectorCommands {
    /** Runs the queue to feed game pieces. */
    fun runQueue(effector: Effector): Command {
        return Commands.run({ effector.setQueueVoltage(Effector.QUEUE_VOLTAGE) }, effector)
    }

    /** Stops the queue. */
    fun stopQueue(effector: Effector): Command {
        return Commands.run({ effector.setQueueVoltage(Volts.of(0.0)) }, effector)
    }

    /** Indexes a game piece in the queue. */
    fun index(effector: Effector): Command {
        return Commands.run({
            if (effector.isFull()) {
                effector.setQueueVoltage(Volts.of(0.0))
            } else {
                effector.setQueueVoltage(Effector.QUEUE_VOLTAGE)
            }
        }, effector)
    }
    
    /** Shoots a game piece. */
    fun shoot(effector: Effector): Command {
        return Commands.sequence(
            Commands.runOnce({ effector.setLauncherVelocity(Effector.SHOOT_VELOCITY) }, effector),
            Commands.waitSeconds(0.5), 
            Commands.run({ effector.setQueueVoltage(Effector.QUEUE_VOLTAGE) }, effector)
        )
    }
    
    /** Places a game piece. */
    fun place(effector: Effector): Command {
        return Commands.run({
            effector.setLauncherVelocity(Effector.PLACE_VELOCITY)
            effector.setQueueVoltage(Effector.QUEUE_VOLTAGE)
        }, effector)
    }

    /** Ejects a game piece. */
    fun eject(effector: Effector): Command {
        return Commands.run({
            effector.setLauncherVelocity(RotationsPerSecond.of(0.0))
            effector.setQueueVoltage(Effector.QUEUE_EJECT_VOLTAGE)
        }, effector)
    }

    /** Spins up the launcher to a target velocity. */
    fun spinUp(effector: Effector, velocity: AngularVelocity): Command {
        return Commands.run({ effector.setLauncherVelocity(velocity) }, effector)
    }

    /** Feeds the queue. */
    fun feed(effector: Effector): Command {
        return Commands.run({ effector.setQueueVoltage(Effector.QUEUE_VOLTAGE) }, effector)
    }
}
