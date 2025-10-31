package frc.robot.commands

import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import frc.robot.subsystems.elevator.Elevator

/**
 * Factory class for creating elevator commands.
 * Centralizes command creation for better organization and maintainability.
 */
object ElevatorCommands {
    /**
     * Creates a command that moves the elevator up at constant speed.
     * 
     * @param elevator The elevator subsystem
     * @return Command that moves elevator up while held
     */
    fun moveUp(elevator: Elevator): Command {
        return Commands.run({ elevator.moveUp() }, elevator)
    }
    
    /**
     * Creates a command that moves the elevator down at constant speed.
     * 
     * @param elevator The elevator subsystem
     * @return Command that moves elevator down while held
     */
    fun moveDown(elevator: Elevator): Command {
        return Commands.run({ elevator.moveDown() }, elevator)
    }
    
    /**
     * Creates a command that stops the elevator.
     * 
     * @param elevator The elevator subsystem
     * @return Command that stops the elevator
     */
    fun stop(elevator: Elevator): Command {
        return Commands.run({ elevator.stop() }, elevator)
    }
    
    /**
     * Creates a command that moves the elevator to a specific position.
     * 
     * @param elevator The elevator subsystem
     * @param positionMeters Target position in meters
     * @return Command that moves elevator to position
     */
    fun goToPosition(elevator: Elevator, positionMeters: Double): Command {
        return Commands.runOnce({ elevator.setPosition(positionMeters) }, elevator)
    }
    
    /**
     * Creates a command that moves the elevator to the bottom preset.
     * 
     * @param elevator The elevator subsystem
     * @return Command that moves elevator to bottom
     */
    fun goToBottom(elevator: Elevator): Command {
        return Commands.runOnce({ elevator.goToBottom() }, elevator)
    }
    
    /**
     * Creates a command that moves the elevator to the middle preset.
     * 
     * @param elevator The elevator subsystem
     * @return Command that moves elevator to middle
     */
    fun goToMid(elevator: Elevator): Command {
        return Commands.runOnce({ elevator.goToMid() }, elevator)
    }
    
    /**
     * Creates a command that moves the elevator to the top preset.
     * 
     * @param elevator The elevator subsystem
     * @return Command that moves elevator to top
     */
    fun goToTop(elevator: Elevator): Command {
        return Commands.runOnce({ elevator.goToTop() }, elevator)
    }
}

