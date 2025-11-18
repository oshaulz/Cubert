package frc.robot.commands

import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import frc.robot.subsystems.shooter.Shooter

object ShooterCommands {
    fun shoot(shooter: Shooter): Command {
        return Commands.run({ shooter.shoot() }, shooter)
    }

    fun stop(shooter: Shooter): Command {
        return Commands.runOnce({ shooter.stop() }, shooter)
    }
}

