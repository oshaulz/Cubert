package frc.robot.commands

import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import frc.robot.subsystems.intake.Intake

object IntakeCommands {
    fun intake(intake: Intake): Command {
        return Commands.sequence(
            Commands.runOnce({ intake.deploy() }, intake),
            Commands.run({ intake.runRollerIntake() }, intake)
        )
    }

    fun stop(intake: Intake): Command {
        return Commands.runOnce({ 
            intake.stow()
            intake.stopRoller()
        }, intake)
    }

    fun eject(intake: Intake): Command {
        return Commands.run({ intake.runRollerEject() }, intake)
    }
    
    fun deploy(intake: Intake): Command {
        return Commands.runOnce({ intake.deploy() }, intake)
    }

    fun stow(intake: Intake): Command {
        return Commands.runOnce({ intake.stow() }, intake)
    }
}

