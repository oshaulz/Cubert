package frc.robot.subsystems.singulator

import edu.wpi.first.units.Units.Volts
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands

/**
 * Commands for the Singulator subsystem.
 */
object SingulatorCommands {
    /** Intakes game pieces until one is detected. */
    fun intake(singulator: Singulator): Command {
        return Commands.run({
            if (singulator.hasCube()) {
                singulator.setRollerVoltage(Volts.of(0.0))
            } else {
                singulator.setRollerVoltage(Singulator.INTAKE_VOLTAGE)
            }
        }, singulator)
    }

    /** Feeds the game piece. */
    fun feed(singulator: Singulator): Command {
        return Commands.run({
            singulator.setRollerVoltage(Singulator.FEED_VOLTAGE)
        }, singulator)
    }

    /** Ejects the game piece. */
    fun eject(singulator: Singulator): Command {
        return Commands.run({
            singulator.setRollerVoltage(Singulator.EJECT_VOLTAGE)
        }, singulator)
    }

    /** Stops the singulator. */
    fun stop(singulator: Singulator): Command {
        return Commands.run({
            singulator.setRollerVoltage(Volts.of(0.0))
        }, singulator)
    }
}
