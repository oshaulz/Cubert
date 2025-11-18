package frc.robot.commands

import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import frc.robot.subsystems.collector.Collector

object CollectorCommands {
    fun collect(collector: Collector): Command {
        return Commands.run({ collector.collect() }, collector)
    }

    fun stop(collector: Collector): Command {
        return Commands.runOnce({ collector.stop() }, collector)
    }

    fun eject(collector: Collector): Command {
        return Commands.run({ collector.eject() }, collector)
    }
}

