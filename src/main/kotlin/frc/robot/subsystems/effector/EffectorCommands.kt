package frc.robot.subsystems.effector

import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.units.Units

object EffectorCommands {
    fun runQueue(effector: Effector): Command {
        return Commands.run({ effector.setQueueVoltage(Effector.QUEUE_VOLTAGE) }, effector)
    }

    fun stopQueue(effector: Effector): Command {
        return Commands.run({ effector.setQueueVoltage(0.0) }, effector)
    }

    fun index(effector: Effector): Command {
        return Commands.run({
            if (effector.isFull()) {
                effector.setQueueVoltage(0.0)
            } else {
                effector.setQueueVoltage(Effector.QUEUE_VOLTAGE)
            }
        }, effector)
    }
    
    fun shoot(effector: Effector): Command {
        return Commands.sequence(
            Commands.runOnce({ effector.setLauncherVelocity(Effector.SHOOT_VELOCITY_RPS) }, effector),
            Commands.waitSeconds(0.5), 
            Commands.run({ effector.setQueueVoltage(Effector.QUEUE_VOLTAGE) }, effector)
        )
    }
    
    fun place(effector: Effector): Command {
        return Commands.run({
            effector.setLauncherVelocity(Effector.PLACE_VELOCITY_RPS)
            effector.setQueueVoltage(Effector.QUEUE_VOLTAGE)
        }, effector)
    }

    fun eject(effector: Effector): Command {
        return Commands.run({
            effector.setLauncherVelocity(0.0)
            effector.setQueueVoltage(Effector.QUEUE_EJECT_VOLTAGE)
        }, effector)
    }

    fun spinUp(effector: Effector, velocityRps: Double): Command {
        return Commands.run({ effector.setLauncherVelocity(velocityRps) }, effector)
    }

    fun feed(effector: Effector): Command {
        return Commands.run({ effector.setQueueVoltage(Effector.QUEUE_VOLTAGE) }, effector)
    }
}
