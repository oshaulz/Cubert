package frc.robot.subsystems.singulator

import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands

object SingulatorCommands {
    fun intake(singulator: Singulator): Command {
        return Commands.run({
            if (singulator.hasCube()) {
                singulator.setRollerVoltage(0.0)
            } else {
                singulator.setRollerVoltage(Singulator.INTAKE_VOLTAGE)
            }
        }, singulator)
    }

    fun feed(singulator: Singulator): Command {
        return Commands.run({
            singulator.setRollerVoltage(Singulator.FEED_VOLTAGE)
        }, singulator)
    }

    fun eject(singulator: Singulator): Command {
        return Commands.run({
            singulator.setRollerVoltage(Singulator.EJECT_VOLTAGE)
        }, singulator)
    }

    fun stop(singulator: Singulator): Command {
        return Commands.run({
            singulator.setRollerVoltage(0.0)
        }, singulator)
    }
}
