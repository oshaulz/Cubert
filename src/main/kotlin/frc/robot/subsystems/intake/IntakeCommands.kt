package frc.robot.subsystems.intake

import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands

object IntakeCommands {
    fun intake(intake: Intake): Command {
        return Commands.run({
            intake.setPivotPosition(Intake.DEPLOY_POSITION_ROT)
            intake.setRollerVoltage(Intake.INTAKE_VOLTAGE)
        }, intake)
    }

    fun eject(intake: Intake): Command {
        return Commands.run({
            intake.setPivotPosition(Intake.DEPLOY_POSITION_ROT)
            intake.setRollerVoltage(Intake.EJECT_VOLTAGE)
        }, intake)
    }

    fun stow(intake: Intake): Command {
        return Commands.run({
            intake.setPivotPosition(Intake.STOW_POSITION_ROT)
            intake.setRollerVoltage(0.0)
        }, intake)
    }
    
    fun stopRoller(intake: Intake): Command {
        return Commands.run({
             intake.setRollerVoltage(0.0)
        }, intake)
    }
}
