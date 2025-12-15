package frc.robot.subsystems.elevator

import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands

object ElevatorCommands {
    fun goToLevel1(elevator: Elevator): Command {
        return Commands.run({ elevator.setPosition(Elevator.LEVEL_1_METERS) }, elevator)
    }

    fun goToLevel2(elevator: Elevator): Command {
        return Commands.run({ elevator.setPosition(Elevator.LEVEL_2_METERS) }, elevator)
    }

    fun goToLevel3(elevator: Elevator): Command {
        return Commands.run({ elevator.setPosition(Elevator.LEVEL_3_METERS) }, elevator)
    }

    fun goToLevel4(elevator: Elevator): Command {
        return Commands.run({ elevator.setPosition(Elevator.LEVEL_4_METERS) }, elevator)
    }
    
    fun goToPosition(elevator: Elevator, meters: Double): Command {
        return Commands.run({ elevator.setPosition(meters) }, elevator)
    }
}
