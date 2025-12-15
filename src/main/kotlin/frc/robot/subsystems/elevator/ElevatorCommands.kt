package frc.robot.subsystems.elevator

import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands

/**
 * Commands for the Elevator subsystem.
 */
object ElevatorCommands {
    /** Moves the elevator to Level 1 (Bottom). */
    fun goToLevel1(elevator: Elevator): Command {
        return Commands.run({ elevator.setPosition(Elevator.LEVEL_1) }, elevator)
    }

    /** Moves the elevator to Level 2. */
    fun goToLevel2(elevator: Elevator): Command {
        return Commands.run({ elevator.setPosition(Elevator.LEVEL_2) }, elevator)
    }

    /** Moves the elevator to Level 3. */
    fun goToLevel3(elevator: Elevator): Command {
        return Commands.run({ elevator.setPosition(Elevator.LEVEL_3) }, elevator)
    }

    /** Moves the elevator to Level 4 (Top). */
    fun goToLevel4(elevator: Elevator): Command {
        return Commands.run({ elevator.setPosition(Elevator.LEVEL_4) }, elevator)
    }
    
    /** Moves the elevator to a specific position. */
    fun goToPosition(elevator: Elevator, position: Distance): Command {
        return Commands.run({ elevator.setPosition(position) }, elevator)
    }
}
