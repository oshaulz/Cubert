package frc.robot.subsystems.intake

import edu.wpi.first.units.Units.Rotations
import edu.wpi.first.units.Units.Volts
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Voltage
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands

/**
 * Commands for the Intake subsystem.
 */
object IntakeCommands {
    /** Deploys the intake and runs the roller to intake game pieces. */
    fun intake(intake: Intake): Command {
        return Commands.run({
            intake.setPivotPosition(Intake.DEPLOY_POSITION)
            intake.setRollerVoltage(Intake.INTAKE_VOLTAGE)
        }, intake)
    }

    /** Deploys the intake and runs the roller to eject game pieces. */
    fun eject(intake: Intake): Command {
        return Commands.run({
            intake.setPivotPosition(Intake.DEPLOY_POSITION)
            intake.setRollerVoltage(Intake.EJECT_VOLTAGE)
        }, intake)
    }

    /** Stows the intake and stops the roller. */
    fun stow(intake: Intake): Command {
        return Commands.run({
            intake.setPivotPosition(Intake.STOW_POSITION)
            intake.setRollerVoltage(Volts.of(0.0))
        }, intake)
    }
    
    /** Stops the roller. */
    fun stopRoller(intake: Intake): Command {
        return Commands.run({
             intake.setRollerVoltage(Volts.of(0.0))
        }, intake)
    }
}
